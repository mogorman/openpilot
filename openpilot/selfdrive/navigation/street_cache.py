"""Street names saved on the device, used with no signal."""
import math
import time
from pathlib import Path

import numpy as np
import requests

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths

MAX_DISTANCE_M = 20.0
MAX_PIECES = 1500000
SAVE_EVERY = 5
# Road class rank, used to prefer the mainline over a link or ramp that is nearer.
CLASSES = {
  "motorway": 4,
  "motorway_link": 3,
  "trunk": 3,
  "trunk_link": 2,
  "primary": 2,
  "primary_link": 1,
  "secondary": 1,
}
_cache = None
_mtime = None


def cache_path() -> Path:
  root = Path(Paths.comma_home() if PC else "/data") / "navigation"
  root.mkdir(parents=True, exist_ok=True)
  return root / "street_names.npz"


def progress_path() -> Path:
  return cache_path().with_suffix(".progress.npz")


def has_progress() -> bool:
  return progress_path().exists()


def nearest_name(longitude: float, latitude: float) -> str:
  data = _load()
  if data is None:
    return ""
  starts, ends, names, _speeds, _ranks, grid = data
  cell = (int(latitude * 100), int(longitude * 100))
  best_distance = MAX_DISTANCE_M + 1.0
  best = ""
  point = np.array([latitude, longitude])
  scale = np.array([111320.0, 111320.0 * math.cos(math.radians(latitude))])
  for dy in (-1, 0, 1):
    for dx in (-1, 0, 1):
      for index in grid.get((cell[0] + dy, cell[1] + dx), ()):
        start = starts[index]
        end = ends[index]
        span = end - start
        length = float(span @ span) or 1e-18
        along = min(1.0, max(0.0, float((point - start) @ span) / length))
        nearest = start + along * span
        distance = float(np.linalg.norm((point - nearest) * scale))
        if distance < best_distance:
          best_distance = distance
          best = str(names[index])
  return best if best_distance <= MAX_DISTANCE_M else ""


def nearest_limit(longitude: float, latitude: float) -> int:
  """Posted limit in mph for the road under the car. 0 when the file has none."""
  data = _load()
  if data is None:
    return 0
  starts, ends, _names, speeds, ranks, grid = data
  cell = (int(latitude * 100), int(longitude * 100))
  best_distance = MAX_DISTANCE_M + 1.0
  best_speed = 0
  # Nearest speed>0 segment, highest road class first. The closest segment can
  # be a speed-0 ramp or frontage piece while the mainline sits nearby.
  near_distance = MAX_DISTANCE_M + 1.0
  near_speed = 0
  near_rank = -1
  point = np.array([latitude, longitude])
  scale = np.array([111320.0, 111320.0 * math.cos(math.radians(latitude))])
  for dy in (-1, 0, 1):
    for dx in (-1, 0, 1):
      for index in grid.get((cell[0] + dy, cell[1] + dx), ()):
        start = starts[index]
        end = ends[index]
        span = end - start
        length = float(span @ span) or 1e-18
        along = min(1.0, max(0.0, float((point - start) @ span) / length))
        nearest = start + along * span
        distance = float(np.linalg.norm((point - nearest) * scale))
        speed = int(speeds[index])
        rank = int(ranks[index])
        if distance < best_distance:
          best_distance = distance
          best_speed = speed
        if speed > 0 and distance <= MAX_DISTANCE_M and (
          rank > near_rank or (rank == near_rank and distance < near_distance)
        ):
          near_distance = distance
          near_speed = speed
          near_rank = rank
  if best_distance > MAX_DISTANCE_M:
    return 0
  if best_speed > 0:
    return best_speed
  return near_speed


def next_name(longitude: float, latitude: float, bearing_deg: float, current: str, speed_mps: float) -> str:
  """First different street the car is driving toward. Blank when stopped or none is ahead."""
  if not current or speed_mps < 2.0:
    return ""
  data = _load()
  if data is None:
    return ""
  starts, ends, names, _speeds, _ranks, grid = data
  reach = min(500.0, max(180.0, speed_mps * 15.0))
  bearing = math.radians(bearing_deg)
  forward_east, forward_north = math.sin(bearing), math.cos(bearing)
  right_east, right_north = math.cos(bearing), -math.sin(bearing)
  east_scale = 111320.0 * math.cos(math.radians(latitude))
  cell = (int(latitude * 100), int(longitude * 100))
  best_ahead = reach + 1.0
  best = ""
  for dy in (-1, 0, 1):
    for dx in (-1, 0, 1):
      for index in grid.get((cell[0] + dy, cell[1] + dx), ()):
        name = str(names[index])
        if not name or name == current:
          continue
        ahead = _ahead_distance(
          starts[index], ends[index], latitude, longitude, east_scale,
          forward_east, forward_north, right_east, right_north, reach,
        )
        if ahead is not None and ahead < best_ahead:
          best_ahead = ahead
          best = name
  return best


def _ahead_distance(start, end, latitude, longitude, east_scale, forward_east, forward_north, right_east, right_north, reach):
  """Meters ahead where this piece meets the car's path, or None."""
  def place(point):
    north = (float(point[0]) - latitude) * 111320.0
    east = (float(point[1]) - longitude) * east_scale
    return east * forward_east + north * forward_north, east * right_east + north * right_north

  forward0, right0 = place(start)
  forward1, right1 = place(end)
  if abs(right0 - right1) < 0.5:
    if abs(right0) > 18.0:
      return None
    near, far = (forward0, forward1) if forward0 <= forward1 else (forward1, forward0)
    if far < 30.0 or near > reach:
      return None
    # Beside the car, or starting just ahead on the same line. A second name
    # for this highway, not a new street.
    if near < 40.0:
      return None
    return near
  if right0 * right1 <= 0.0:
    crossed = right0 / (right0 - right1)
    ahead = forward0 + crossed * (forward1 - forward0)
    if 30.0 <= ahead <= reach:
      return ahead
    return None
  closer = max(0.0, min(1.0, -right0 / (right1 - right0)))
  lateral = abs(right0 + closer * (right1 - right0))
  ahead = forward0 + closer * (forward1 - forward0)
  # The other name of the road you are already on runs alongside, not across.
  if min(forward0, forward1) < 40.0 and lateral <= 12.0:
    return None
  if lateral <= 12.0 and 30.0 <= ahead <= reach:
    return ahead
  return None


def _load():
  global _cache, _mtime
  path = cache_path()
  if not path.exists():
    return None
  mtime = path.stat().st_mtime
  if _cache is not None and _mtime == mtime:
    return _cache
  saved = np.load(path, allow_pickle=True)
  starts = saved["starts"]
  ends = saved["ends"]
  names = saved["names"]
  speeds = saved["speeds"] if "speeds" in saved.files else np.zeros(len(names), np.int16)
  ranks = saved["ranks"] if "ranks" in saved.files else np.zeros(len(names), np.int16)
  grid: dict[tuple[int, int], list[int]] = {}
  # Yield while the big file is opened so the camera can keep drawing.
  # Index every cell the piece crosses. A long road was missed when only its start was indexed.
  for index, (start, end) in enumerate(zip(starts, ends)):
    span = max(abs(float(end[0] - start[0])), abs(float(end[1] - start[1])))
    steps = max(1, int(span * 100) + 1)
    for step in range(steps + 1):
      t = step / steps
      lat = float(start[0]) + (float(end[0]) - float(start[0])) * t
      lon = float(start[1]) + (float(end[1]) - float(start[1])) * t
      cell = (int(lat * 100), int(lon * 100))
      bucket = grid.get(cell)
      if bucket is None:
        grid[cell] = [index]
      elif bucket[-1] != index:
        bucket.append(index)
    if index and index % 20000 == 0:
      time.sleep(0.01)
  _cache = (starts, ends, names, speeds, ranks, grid)
  _mtime = mtime
  return _cache


def _same_area(saved, south: float, north: float, west: float, east: float) -> bool:
  """Mostly overlapping boxes. A shifted GPS fix or county lookup must not reset a download."""
  overlap = (
    max(0.0, min(north, float(saved["north"])) - max(south, float(saved["south"])))
    * max(0.0, min(east, float(saved["east"])) - max(west, float(saved["west"])))
  )
  return overlap > 0.5 * (north - south) * (east - west)


def _load_progress(south: float, north: float, west: float, east: float):
  path = progress_path()
  if not path.exists():
    return None
  try:
    saved = np.load(path, allow_pickle=True)
    if not _same_area(saved, south, north, west, east):
      return None
    if int(saved["order"]) != 5:
      return None
    speeds = saved["speeds"].tolist() if "speeds" in saved.files else [0] * len(saved["names"])
    ranks = saved["ranks"].tolist() if "ranks" in saved.files else [0] * len(saved["names"])
    return (
      saved["starts"].tolist(),
      saved["ends"].tolist(),
      [str(name) for name in saved["names"]],
      [int(speed) for speed in speeds],
      [int(rank) for rank in ranks],
      int(saved["done"]),
      float(saved["south"]),
      float(saved["north"]),
      float(saved["west"]),
      float(saved["east"]),
    )
  except Exception:
    return None


def _save_progress(starts, ends, names, speeds, ranks, done: int, south: float, north: float, west: float, east: float) -> None:
  if not names:
    return
  np.savez_compressed(
    progress_path(),
    starts=np.asarray(starts, np.float64),
    ends=np.asarray(ends, np.float64),
    names=np.asarray(names),
    speeds=np.asarray(speeds, np.int16),
    ranks=np.asarray(ranks, np.int16),
    done=np.int32(done),
    south=np.float64(south),
    north=np.float64(north),
    west=np.float64(west),
    east=np.float64(east),
    order=np.int32(5),
  )
  np.savez_compressed(
    cache_path(),
    starts=np.asarray(starts, np.float64),
    ends=np.asarray(ends, np.float64),
    names=np.asarray(names),
    speeds=np.asarray(speeds, np.int16),
    ranks=np.asarray(ranks, np.int16),
  )


def download_area(south: float, north: float, west: float, east: float, on_progress) -> int:
  """Save streets in the box, including unnamed speed-tagged and mainline roads. Returns how many street pieces were saved."""
  starts: list[tuple[float, float]] = []
  ends: list[tuple[float, float]] = []
  names: list[str] = []
  speeds: list[int] = []
  ranks: list[int] = []
  seen: set[tuple] = set()
  done = 0
  loaded = _load_progress(south, north, west, east)
  if loaded is not None:
    # Keep the saved box so the resumed box index lines up with what was done.
    starts, ends, names, speeds, ranks, done, south, north, west, east = loaded
  boxes = list(_boxes(south, north, west, east))
  for index, box in enumerate(boxes, start=1):
    on_progress(index, len(boxes))
    if index <= done:
      continue
    ways = []
    # OpenStreetMap only. Census uses a second name for the same road,
    # so State Road 7 and US 441 were both saved.
    try:
      ways.extend(_ways(*box))
    except Exception:
      pass
    for name, points, limit, rank in ways:
      name = _short_name(name)
      key = _way_key(name, points)
      if key in seen:
        continue
      seen.add(key)
      for first, second in zip(points, points[1:]):
        starts.append(first)
        ends.append(second)
        names.append(name)
        speeds.append(limit)
        ranks.append(rank)
        if len(names) >= MAX_PIECES:
          break
    if len(names) >= MAX_PIECES:
      _save_progress(starts, ends, names, speeds, ranks, index, south, north, west, east)
      break
    if index % SAVE_EVERY == 0 or index == len(boxes):
      _save_progress(starts, ends, names, speeds, ranks, index, south, north, west, east)
    time.sleep(1.5)
  if not names:
    return 0
  np.savez_compressed(
    cache_path(),
    starts=np.asarray(starts, np.float64),
    ends=np.asarray(ends, np.float64),
    names=np.asarray(names),
    speeds=np.asarray(speeds, np.int16),
    ranks=np.asarray(ranks, np.int16),
  )
  progress_path().unlink(missing_ok=True)
  return len(names)


def _short_name(name: str) -> str:
  """One spelling per road. West and W are the same, so the file can hold other streets."""
  words = {
    "north": "N", "south": "S", "east": "E", "west": "W",
    "northeast": "NE", "northwest": "NW", "southeast": "SE", "southwest": "SW",
    "n": "N", "s": "S", "e": "E", "w": "W", "ne": "NE", "nw": "NW", "se": "SE", "sw": "SW",
    "boulevard": "Blvd", "blvd": "Blvd", "road": "Rd", "rd": "Rd",
    "street": "St", "st": "St", "avenue": "Ave", "ave": "Ave",
    "drive": "Dr", "dr": "Dr", "lane": "Ln", "ln": "Ln",
    "court": "Ct", "ct": "Ct", "terrace": "Ter", "ter": "Ter",
    "parkway": "Pkwy", "pkwy": "Pkwy", "highway": "Hwy", "hwy": "Hwy",
    "place": "Pl", "pl": "Pl", "circle": "Cir", "cir": "Cir",
    "trail": "Trl", "trl": "Trl",
  }
  parts = ["".join(ch for ch in word if ch.isalnum()) for word in name.lower().replace(".", " ").split()]
  parts = [word for word in parts if word]
  if not parts:
    return name.strip()
  short = []
  for index, word in enumerate(parts):
    if word in words and (index == 0 or index == len(parts) - 1):
      short.append(words[word])
    elif word in words and index == 1 and parts[0] in words:
      short.append(words[word])
    else:
      short.append(word.capitalize())
  return " ".join(short)


def _way_key(name: str, points: list[tuple[float, float]]) -> tuple:
  """Same road from Census and OpenStreetMap is only kept once."""
  first = points[0]
  last = points[-1]
  return (
    name.strip().lower(),
    round(first[0], 4),
    round(first[1], 4),
    round(last[0], 4),
    round(last[1], 4),
  )


def _tiger_ways(south: float, north: float, west: float, east: float):
  """US Census roads. Each way is (name, [(lat, lon), ...])."""
  ways = []
  for layer in (8, 6, 2):
    offset = 0
    while offset < 6000:
      reply = requests.get(
        f"https://tigerweb.geo.census.gov/arcgis/rest/services/TIGERweb/Transportation/MapServer/{layer}/query",
        params={
          "geometry": f"{west},{south},{east},{north}",
          "geometryType": "esriGeometryEnvelope",
          "inSR": "4326",
          "outSR": "4326",
          "spatialRel": "esriSpatialRelIntersects",
          "outFields": "NAME,BASENAME",
          "returnGeometry": "true",
          "f": "json",
          "resultOffset": offset,
          "resultRecordCount": 1000,
        },
        timeout=40,
      )
      reply.raise_for_status()
      payload = reply.json()
      features = payload.get("features") or []
      for feature in features:
        attrs = feature.get("attributes") or {}
        name = attrs.get("NAME") or attrs.get("BASENAME")
        paths = (feature.get("geometry") or {}).get("paths") or []
        if not name:
          continue
        for path in paths:
          points = [(float(point[1]), float(point[0])) for point in path if len(point) >= 2]
          if len(points) >= 2:
            ways.append((str(name), points))
      if not payload.get("exceededTransferLimit") or not features:
        break
      offset += len(features)
  return ways


def _boxes(south: float, north: float, west: float, east: float, step: float = 0.02):
  """Small boxes, nearest to the car first. The file caps, so far streets must not fill it first."""
  boxes = []
  lat = south
  while lat < north - 1e-6:
    lon = west
    next_lat = min(lat + step, north)
    while lon < east - 1e-6:
      next_lon = min(lon + step, east)
      boxes.append((lat, next_lat, lon, next_lon))
      lon = next_lon
    lat = next_lat
  center_lat = (south + north) / 2.0
  center_lon = (west + east) / 2.0
  boxes.sort(key=lambda box: ((box[0] + box[1]) / 2.0 - center_lat) ** 2 + ((box[2] + box[3]) / 2.0 - center_lon) ** 2)
  return boxes


def _ways(south: float, north: float, west: float, east: float):
  """OpenStreetMap roads. Free public Overpass, no account."""
  # Named local streets plus larger roads, maxspeed-tagged ways even when
  # unnamed, and highway mainlines which often carry only a ref (I 95).
  classes = (
    "residential|tertiary|tertiary_link|unclassified|living_street|service|"
    + "secondary|secondary_link|primary|primary_link|trunk|trunk_link|motorway|motorway_link"
  )
  box = f"({south},{west},{north},{east})"
  query = (
    '[out:json][timeout:60];('
    + f'way["highway"]["name"]["highway"~"^{classes}$"]{box};'
    + f'way["highway"]["maxspeed"]["highway"~"^{classes}$"]{box};'
    + f'way["highway"]["highway"~"^(motorway|motorway_link|trunk|trunk_link)$"]{box};'
    + ');out geom;'
  )
  last_error = None
  elements = None
  # Overpass instances answer with transient 504s and 429s under load; honor
  # Retry-After and keep retrying until a mirror succeeds so no box is skipped.
  for _ in range(24):
    for url in ("https://overpass.kumi.systems/api/interpreter", "https://overpass-api.de/api/interpreter"):
      try:
        reply = requests.post(url, data={"data": query}, headers={"User-Agent": "jvePilot/1.0"}, timeout=20)
        if reply.status_code == 429:
          wait = reply.headers.get("retry-after") or "60"
          last_error = OSError(f"{url.split('/')[2]} rate limited")
          time.sleep(min(300, max(5, int(wait) if wait.isdigit() else 60)))
          continue
        reply.raise_for_status()
        elements = reply.json().get("elements") or []
        break
      except Exception as error:
        last_error = error
        elements = None
        time.sleep(1.5)
    if elements is not None:
      break
  if elements is None:
    raise last_error or OSError("street download failed")
  return _parse_ways(elements)


def _parse_ways(elements):
  """Turn Overpass elements into (name, points, speed_mph, class_rank)."""
  ways = []
  for element in elements:
    tags = element.get("tags") or {}
    # Unnamed mainlines usually still carry a ref; show it, match on it.
    name = tags.get("name") or tags.get("ref") or ""
    geometry = element.get("geometry") or []
    if len(geometry) < 2:
      continue
    points = [(float(point["lat"]), float(point["lon"])) for point in geometry]
    ways.append((
      str(name),
      points,
      _speed_mph(tags.get("maxspeed")),
      CLASSES.get(tags.get("highway"), 0),
    ))
  return ways


def _speed_mph(raw) -> int:
  """OpenStreetMap maxspeed. A bare number is km/h. 0 when it is missing or not a limit."""
  if not raw:
    return 0
  text = str(raw).strip().lower()
  number = ""
  for ch in text:
    if ch.isdigit():
      number += ch
    elif number:
      break
  if not number:
    return 0
  value = int(number)
  mph = value if "mph" in text else int(round(value * 0.621371))
  if mph < 5 or mph > 85:
    return 0
  return mph
