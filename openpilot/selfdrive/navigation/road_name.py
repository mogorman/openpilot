"""Current road name from the saved street file. Blank until that area has been downloaded."""
import threading
import time

ZOOM = 15
LIMIT_HOLD_S = 15.0
_name = ""
_next = ""
_size = 42
_limit = 0
_candidate = ""
_lock = threading.Lock()
_started = False


def road_name() -> str:
  with _lock:
    return _name


def next_road() -> str:
  with _lock:
    return _next


def road_limit() -> int:
  with _lock:
    return _limit


def road_text_size() -> int:
  with _lock:
    return _size


def start_road_names() -> None:
  global _started
  if _started:
    return
  _started = True
  threading.Thread(target=_loop, name="road_name", daemon=True).start()


def _loop() -> None:
  global _name, _next, _size, _limit, _candidate
  from openpilot.selfdrive.navigation.helpers import latest_gps_source
  from openpilot.selfdrive.ui.ui_state import ui_state

  params = None
  limit_at = 0.0
  while True:
    try:
      if params is None:
        from openpilot.common.params import Params
        params = Params()
      names_on = params.get_bool("StreetNames")
      limit_on = params.get_bool("SpeedLimit")
      if not names_on and not limit_on:
        with _lock:
          _name = ""
          _next = ""
          _candidate = ""
          _limit = 0
          _size = _read_size(params)
        time.sleep(1)
        continue
      source = latest_gps_source(ui_state.sm)
      if source is None:
        with _lock:
          _name = ""
          _next = ""
          _candidate = ""
          _limit = 0
          _size = _read_size(params)
        time.sleep(1)
        continue
      gps = ui_state.sm[source]
      from openpilot.selfdrive.navigation.street_cache import nearest_limit, nearest_name, next_name
      # Saved file only. Asking the comma map while driving can freeze the camera.
      found = nearest_name(float(gps.longitude), float(gps.latitude)) if names_on else ""
      limit = nearest_limit(float(gps.longitude), float(gps.latitude)) if limit_on else 0
      speed = float(gps.speed)
      # Bearing is unreliable while creeping, and that first guess is the street
      # you are already on. Keep the last next street through a stop.
      looked = ""
      if names_on and found and speed >= 3.0:
        looked = next_name(float(gps.longitude), float(gps.latitude), float(gps.bearingDeg), found, speed)
      with _lock:
        _size = _read_size(params)
        if not limit_on:
          _limit = 0
        elif limit > 0:
          _limit = limit
          limit_at = time.monotonic()
        elif _limit and time.monotonic() - limit_at < LIMIT_HOLD_S:
          pass  # Hold the last limit through short gaps, like merging onto a highway.
        else:
          _limit = 0
        if not names_on:
          _name = ""
          _next = ""
          _candidate = ""
        else:
          _name = found or ""
          if not found:
            _next = ""
            _candidate = ""
          elif looked and looked != found:
            if looked == _candidate:
              _next = looked
            _candidate = looked
          elif speed >= 3.0:
            # Moving, and nothing different is ahead. Drop a stale second name.
            _next = ""
            _candidate = ""
          elif _next == found:
            _next = ""
            _candidate = ""
          else:
            _candidate = ""
    except Exception:
      with _lock:
        _name = ""
        _next = ""
        _limit = 0
    time.sleep(1)


def _read_size(params) -> int:
  try:
    size = int(params.get("StreetNameSize", return_default=True))
  except (TypeError, ValueError):
    size = 42
  return min(78, max(30, size))
