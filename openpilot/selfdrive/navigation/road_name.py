"""Current road name from the saved street file. Blank until that area has been downloaded."""
import threading
import time

ZOOM = 15
_name = ""
_lock = threading.Lock()
_started = False


def road_name() -> str:
  with _lock:
    return _name


def start_road_names() -> None:
  global _started
  if _started:
    return
  _started = True
  threading.Thread(target=_loop, name="road_name", daemon=True).start()


def _loop() -> None:
  global _name
  from openpilot.selfdrive.navigation.helpers import latest_gps_source
  from openpilot.selfdrive.ui.ui_state import ui_state

  params = None
  while True:
    try:
      if params is None:
        from openpilot.common.params import Params
        params = Params()
      if not params.get_bool("StreetNames"):
        with _lock:
          _name = ""
        time.sleep(2)
        continue
      source = latest_gps_source(ui_state.sm)
      if source is None:
        with _lock:
          _name = ""
        time.sleep(2)
        continue
      gps = ui_state.sm[source]
      from openpilot.selfdrive.navigation.street_cache import nearest_name
      # Saved file only. Asking the comma map while driving can freeze the camera.
      found = nearest_name(float(gps.longitude), float(gps.latitude))
      with _lock:
        _name = found or ""
    except Exception:
      with _lock:
        _name = ""
    time.sleep(2)
