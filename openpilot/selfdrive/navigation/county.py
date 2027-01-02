"""Save every road in the county the car is in, so names work later with no signal."""
import math
import socket
import threading
import time

import requests

from openpilot.selfdrive.navigation.pmtiles import PMTiles
from openpilot.selfdrive.navigation.road_name import ZOOM
from openpilot.selfdrive.navigation.tiles import RemoteTiles

MAX_TILES = 4000
NEARBY_MILES = 25.0
_lock = threading.Lock()
_button = "Download"
_detail = "Saves the street names for the county you are in, including local streets. Needs internet and GPS. A very large county is skipped."
_running = False
_thread = None
_watch_started = False


def county_button() -> str:
  with _lock:
    if _button == "Download":
      try:
        from openpilot.selfdrive.navigation.street_cache import has_progress
        if has_progress():
          return "Resume"
      except Exception:
        pass
    return _button


def county_detail() -> str:
  with _lock:
    return _detail


def start_county_download() -> None:
  global _running, _button, _detail, _thread
  with _lock:
    if _thread is not None and _thread.is_alive():
      return
    _running = True
    _button = "Working"
    _detail = "Turning on the satellite receiver."
  try:
    from openpilot.common.params import Params
    Params().put_bool("NeedMapGps", True)
  except Exception:
    pass
  _thread = threading.Thread(target=_run, name="county_download", daemon=True)
  _thread.start()


def resume_if_partial() -> None:
  """Keep going after a reboot if a download was left unfinished."""
  try:
    from openpilot.selfdrive.navigation.street_cache import has_progress
    if has_progress():
      start_county_download()
  except Exception:
    pass


def start_network_watch() -> None:
  """Pick the download back up when the internet returns."""
  global _watch_started
  if _watch_started:
    return
  _watch_started = True
  threading.Thread(target=_watch_network, name="street_net", daemon=True).start()


def _online() -> bool:
  try:
    with socket.create_connection(("1.1.1.1", 53), timeout=3):
      return True
  except Exception:
    return False


def _watch_network() -> None:
  while True:
    time.sleep(30)
    try:
      from openpilot.selfdrive.navigation.street_cache import has_progress
      if not has_progress() or (_thread is not None and _thread.is_alive()) or not _online():
        continue
      _set("Resume", "Internet is back. Continuing the street download.")
      start_county_download()
    except Exception:
      pass


def _set(button: str, detail: str) -> None:
  global _button, _detail
  with _lock:
    _button = button
    _detail = detail


def _position(sm):
  """A recent non-zero position. Does not require the hasFix flag."""
  now = time.monotonic()
  best = None
  best_time = -1
  for name in ("gpsLocationExternal", "gpsLocation"):
    if sm.recv_frame[name] == 0 or now - sm.recv_time[name] > 30:
      continue
    gps = sm[name]
    if abs(float(gps.latitude)) < 0.01 and abs(float(gps.longitude)) < 0.01:
      continue
    if sm.logMonoTime[name] > best_time:
      best = gps
      best_time = sm.logMonoTime[name]
  return best


def _county_box(latitude: float, longitude: float):
  """US county name and bounds. None if the lookup does not answer."""
  reply = requests.get(
    "https://tigerweb.geo.census.gov/arcgis/rest/services/TIGERweb/State_County/MapServer/1/query",
    params={
      "geometry": f"{longitude},{latitude}",
      "geometryType": "esriGeometryPoint",
      "inSR": "4326",
      "spatialRel": "esriSpatialRelIntersects",
      "outFields": "NAME,BASENAME",
      "returnGeometry": "false",
      "returnExtent": "true",
      "f": "json",
    },
    timeout=25,
  )
  reply.raise_for_status()
  payload = reply.json()
  features = payload.get("features") or []
  if not features:
    return None
  feature = features[0]
  extent = feature.get("extent") or {}
  if not {"xmin", "ymin", "xmax", "ymax"} <= set(extent):
    return None
  attrs = feature.get("attributes") or {}
  name = attrs.get("NAME") or attrs.get("BASENAME") or "this county"
  return str(name), float(extent["ymin"]), float(extent["ymax"]), float(extent["xmin"]), float(extent["xmax"])


def _nearby_box(latitude: float, longitude: float):
  """About 25 miles each way. Used when the county bounds cannot be looked up."""
  north_south = NEARBY_MILES / 69.0
  east_west = NEARBY_MILES / max(10.0, 69.0 * math.cos(math.radians(latitude)))
  return f"{int(NEARBY_MILES)} miles around you", latitude - north_south, latitude + north_south, longitude - east_west, longitude + east_west


def _area(latitude: float, longitude: float):
  try:
    found = _county_box(latitude, longitude)
    if found is not None:
      return found
  except Exception:
    pass
  return _nearby_box(latitude, longitude)


def _tiles(south: float, north: float, west: float, east: float, zoom: int) -> list[tuple[int, int, int]]:
  count = 1 << zoom

  def point(lon: float, lat: float) -> tuple[int, int]:
    x = int((lon + 180.0) / 360.0 * count) % count
    y_norm = (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0
    return x, min(count - 1, max(0, int(y_norm * count)))

  left, top = point(west, north)
  right, bottom = point(east, south)
  if right < left or bottom < top:
    return []
  return [(zoom, x, y) for y in range(top, bottom + 1) for x in range(left, right + 1)]


def _save_comma_map(tiles, name: str) -> bool:
  try:
    archive = PMTiles(RemoteTiles())
  except Exception:
    return False
  saved = 0
  try:
    step = 40
    for start in range(0, len(tiles), step):
      try:
        archive.prefetch(tiles[start:start + step])
        saved = min(start + step, len(tiles))
      except Exception:
        break
      _set("Saving", f"Saving {name}. {saved} of {len(tiles)}.")
  finally:
    archive.close()
  if saved == 0:
    return False
  return True


def _save_public_map(south: float, north: float, west: float, east: float, name: str) -> bool:
  from openpilot.selfdrive.navigation.street_cache import download_area

  _set("Saving public", f"Saving {name}, including local streets.")
  if (north - south) > 0.8 or (east - west) > 0.8:
    name, south, north, west, east = _nearby_box((south + north) / 2, (west + east) / 2)

  def progress(done: int, total: int) -> None:
    _set("Saving public", f"Saving {name}. {done} of {total}.")

  saved = download_area(south, north, west, east, progress)
  if saved <= 0:
    return False
  _set("Saved", f"Saved {name}, including local streets. Turn on Street names. The names stay with no signal.")
  return True


def _run() -> None:
  global _running
  try:
    _set("Working", "Waiting for a satellite fix.")
    import openpilot.cereal.messaging as messaging
    gps_sm = messaging.SubMaster(["gpsLocation", "gpsLocationExternal"])
    gps = None
    for _ in range(240):
      gps_sm.update(1000)
      gps = _position(gps_sm)
      if gps is not None:
        break
      _set("No GPS", "Receiver is on. Stay outside. A first fix can take a couple of minutes.")
    if gps is None:
      _set("No GPS", "Still no satellite fix. Park outside and press the button again.")
      return
    name, south, north, west, east = _area(float(gps.latitude), float(gps.longitude))
    tiles = _tiles(south, north, west, east, ZOOM)
    if not tiles or len(tiles) > MAX_TILES:
      name, south, north, west, east = _nearby_box(float(gps.latitude), float(gps.longitude))
      tiles = _tiles(south, north, west, east, ZOOM)
    if not tiles:
      _set("Failed", "Could not build the map area from this GPS fix.")
      return
    _set("Saving", f"Saving {name}.")
    _save_comma_map(tiles, name)
    if not _save_public_map(south, north, west, east, name):
      _set("No map", "Could not save street names. Check the internet and press the button again.")
      return
  except Exception:
    _set("Failed", "The download did not finish. Check the internet and try again.")
  finally:
    try:
      from openpilot.common.params import Params
      Params().put_bool("NeedMapGps", False)
    except Exception:
      pass
    with _lock:
      _running = False
