"""Street names saved on the device, used with no signal."""
import math
import time
from pathlib import Path

import numpy as np
import requests

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths

MAX_DISTANCE_M = 20.0
MAX_PIECES = 400000
SAVE_EVERY = 5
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
  starts, ends, names, grid = data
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
  grid: dict[tuple[int, int], list[int]] = {}
  # Yield while the big file is opened so the camera can keep drawing.
  for index, (lat, lon) in enumerate(starts):
    grid.setdefault((int(lat * 100), int(lon * 100)), []).append(index)
    if index and index % 20000 == 0:
      time.sleep(0.01)
  _cache = (starts, ends, names, grid)
  _mtime = mtime
  return _cache


def _same_area(saved, south: float, north: float, west: float, east: float) -> bool:
  return (
    abs(float(saved["south"]) - south) < 0.02
    and abs(float(saved["north"]) - north) < 0.02
    and abs(float(saved["west"]) - west) < 0.02
    and abs(float(saved["east"]) - east) < 0.02
  )


def _load_progress(south: float, north: float, west: float, east: float):
  path = progress_path()
  if not path.exists():
    return None
  try:
    saved = np.load(path, allow_pickle=True)
    if not _same_area(saved, south, north, west, east):
      return None
    return (
      saved["starts"].tolist(),
      saved["ends"].tolist(),
      [str(name) for name in saved["names"]],
      int(saved["done"]),
    )
  except Exception:
    return None


def _save_progress(starts, ends, names, done: int, south: float, north: float, west: float, east: float) -> None:
  if not names:
    return
  np.savez_compressed(
    progress_path(),
    starts=np.asarray(starts, np.float64),
    ends=np.asarray(ends, np.float64),
    names=np.asarray(names),
    done=np.int32(done),
    south=np.float64(south),
    north=np.float64(north),
    west=np.float64(west),
    east=np.float64(east),
  )
  np.savez_compressed(cache_path(), starts=np.asarray(starts, np.float64), ends=np.asarray(ends, np.float64), names=np.asarray(names))


def download_area(south: float, north: float, west: float, east: float, on_progress) -> int:
  """Save named streets in the box. Returns how many street pieces were saved."""
  starts: list[tuple[float, float]] = []
  ends: list[tuple[float, float]] = []
  names: list[str] = []
  seen: set[tuple] = set()
  boxes = list(_boxes(south, north, west, east))
  done = 0
  loaded = _load_progress(south, north, west, east)
  if loaded is not None:
    starts, ends, names, done = loaded
  for index, box in enumerate(boxes, start=1):
    on_progress(index, len(boxes))
    if index <= done:
      continue
    ways = []
    # Census covers the major roads. OpenStreetMap adds the inner streets.
    # Ask both every box. A failure on one still keeps the other.
    try:
      ways.extend(_tiger_ways(*box))
    except Exception:
      pass
    try:
      ways.extend(_ways(*box))
    except Exception:
      pass
    for name, points in ways:
      key = _way_key(name, points)
      if key in seen:
        continue
      seen.add(key)
      for first, second in zip(points, points[1:]):
        starts.append(first)
        ends.append(second)
        names.append(name)
        if len(names) >= MAX_PIECES:
          break
    if len(names) >= MAX_PIECES:
      _save_progress(starts, ends, names, index, south, north, west, east)
      break
    if index % SAVE_EVERY == 0 or index == len(boxes):
      _save_progress(starts, ends, names, index, south, north, west, east)
    time.sleep(0.2)
  if not names:
    return 0
  np.savez_compressed(cache_path(), starts=np.asarray(starts, np.float64), ends=np.asarray(ends, np.float64), names=np.asarray(names))
  progress_path().unlink(missing_ok=True)
  return len(names)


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
  lat = south
  while lat < north - 1e-6:
    lon = west
    next_lat = min(lat + step, north)
    while lon < east - 1e-6:
      next_lon = min(lon + step, east)
      yield lat, next_lat, lon, next_lon
      lon = next_lon
    lat = next_lat


def _ways(south: float, north: float, west: float, east: float):
  """OpenStreetMap named roads. Free public Overpass, no account."""
  # Named local streets plus larger roads.
  query = (
    f'[out:json][timeout:40];'
    f'way["highway"]["name"]'
    f'["highway"~"^(residential|tertiary|tertiary_link|unclassified|living_street|service|secondary|secondary_link|primary|primary_link|trunk|trunk_link|motorway|motorway_link)$"]'
    f'({south},{west},{north},{east});out geom;'
  )
  last_error = None
  for url in ("https://overpass-api.de/api/interpreter", "https://overpass.kumi.systems/api/interpreter", "https://overpass.openstreetmap.ru/api/interpreter"):
    for _ in range(2):
      try:
        reply = requests.post(url, data={"data": query}, headers={"User-Agent": "jvePilot/1.0"}, timeout=50)
        reply.raise_for_status()
        elements = reply.json().get("elements") or []
        break
      except Exception as error:
        last_error = error
        elements = None
        time.sleep(1)
    if elements is not None:
      break
  if elements is None:
    raise last_error or OSError("street download failed")
  ways = []
  for element in elements:
    name = (element.get("tags") or {}).get("name")
    geometry = element.get("geometry") or []
    if not name or len(geometry) < 2:
      continue
    points = [(float(point["lat"]), float(point["lon"])) for point in geometry]
    ways.append((str(name), points))
  return ways
