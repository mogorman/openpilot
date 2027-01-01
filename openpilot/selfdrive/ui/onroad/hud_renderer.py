import raylib_nb as rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.selfdrive.navigation.road_name import next_road, road_limit, road_name, road_text_size, start_road_names
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 40
  set_speed: int = 90


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  DISENGAGED = rl.Color(145, 155, 149, 255)
  OVERRIDE = rl.Color(145, 155, 149, 255)  # Added
  ENGAGED = rl.Color(128, 216, 166, 255)
  GREY = rl.Color(166, 166, 166, 255)
  DARK_GREY = rl.Color(114, 114, 114, 255)
  BLACK_TRANSLUCENT = rl.Color(0, 0, 0, 166)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  BORDER_TRANSLUCENT = rl.Color(255, 255, 255, 75)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK


UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()
# Match the driver-monitoring button's relative size.
STATUS_ICON_SIZE = 144


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False

    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    start_road_names()
    self._pill_params = None
    self._pill_checks = 0
    self._eco_level = 0
    self._tethering = False
    self._wifi_manager = None
    self._pill_rects: list[tuple[rl.Rectangle, str]] = []
    self._owning_pill: str | None = None
    self._icon_tex = None

  def _icons(self):
    if self._icon_tex is None:
      s = STATUS_ICON_SIZE
      self._icon_tex = {
        "eco": [gui_app.texture(f"jvepilot/img_acc_eco_{n}.png", s, s) for n in ("off", "1", "2")],
        "tether": gui_app.texture("icons/wifi_strength_full.png", s, s),
      }
    return self._icon_tex

  def _refresh_status_pills(self):
    self._pill_checks += 1
    if self._pill_params is None or self._pill_checks % 10 == 1:
      from openpilot.common.params import Params
      if self._pill_params is None:
        self._pill_params = Params()
      try:
        self._eco_level = int(self._pill_params.get("AccEcoLevel", return_default=True) or 0)
        if self._wifi_manager is None:
          from openpilot.system.ui.lib.wifi_manager import WifiManager
          try:
            # No network scanning while driving; state changes still tracked.
            self._wifi_manager = WifiManager()
            self._wifi_manager.set_active(False)
          except Exception:
            self._wifi_manager = None
        if self._wifi_manager is not None:
          self._tethering = self._wifi_manager.is_tethering_active()
      except Exception:
        pass

  def _apply_pill_action(self, kind: str):
    try:
      if kind == "eco":
        level = int(self._pill_params.get("AccEcoLevel", return_default=True) or 0)
        self._pill_params.put("AccEcoLevel", (level + 1) % 3, block=True)
      elif kind == "tether" and self._wifi_manager is not None:
        self._wifi_manager.set_tethering_active(not self._wifi_manager.is_tethering_active())
      self._pill_checks = 0  # re-read params on the next tick
    except Exception:
      pass

  def _pill_at(self, pos):
    for rect, kind in self._pill_rects:
      if rl.check_collision_point_rec(rl.Vector2(pos.x, pos.y), rect):
        return kind
    return None

  def _process_mouse_events(self):
    # Tap a pill to cycle eco / toggle tethering, like the old button row.
    # Swallow the gesture's press and release flags while owned so the
    # whole-screen "tap opens the sidebar" handler above never sees it.
    events = gui_app.mouse_events
    slot0 = [e for e in events if e.slot == 0]
    press = next((e for e in slot0 if e.left_pressed), None)
    release = next((e for e in slot0 if e.left_released), None)

    target = self._owning_pill
    if target is None and press is not None:
      target = self._pill_at(press.pos)
      if target is not None:
        self._owning_pill = target

    if target is not None:
      for i, ev in enumerate(events):
        if ev.slot == 0 and (ev.left_pressed or ev.left_released):
          events[i] = ev._replace(left_pressed=False, left_released=False)
      if release is not None:
        if self._pill_at(release.pos) == target:
          self._apply_pill_action(target)
        self._owning_pill = None
      return

    super()._process_mouse_events()

  def _draw_status_icons(self, rect: rl.Rectangle):
    """Eco leaves and tethering badge, side by side in the bottom-right corner."""
    self._refresh_status_pills()
    self._pill_rects = []
    icons = self._icons()
    eco_img = icons["eco"][min(2, max(0, self._eco_level))]
    s = STATUS_ICON_SIZE
    # Same distance from the screen edge as the driver-monitoring icon art.
    m = 54
    right = rect.x + rect.width - m - s
    left = right - s - 16
    y = rect.y + rect.height - m - s
    tether_tint = COLORS.ENGAGED if self._tethering else COLORS.DISENGAGED
    for img, kind, x, tint in ((eco_img, "eco", left, rl.WHITE), (icons["tether"], "tether", right, tether_tint)):
      self._pill_rects.append((rl.Rectangle(x, y, s, s), kind))
      rl.draw_texture_v(img, rl.Vector2(x, y), tint)
      if kind == "tether" and not self._tethering:
        # Strike through the wifi fan while the hotspot is off.
        rl.draw_line_ex(
          rl.Vector2(x + s * 0.25, y + s * 0.75),
          rl.Vector2(x + s * 0.75, y + s * 0.25),
          9, rl.Color(240, 240, 240, 255),
        )

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    car_state = sm['carState']

    self.set_speed = car_state.vCruiseCluster
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    if self.is_cruise_set and not ui_state.is_metric:
      self.set_speed *= KM_TO_MILE

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    # Draw the header background
    rl.draw_rectangle_gradient_v(
      int(rect.x),
      int(rect.y),
      int(rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START,
      COLORS.HEADER_GRADIENT_END,
    )

    if self.is_cruise_available:
      self._draw_set_speed(rect)

    self._draw_speed_limit(rect)
    self._draw_current_speed(rect)
    self._draw_road_name(rect)
    self._draw_status_icons(rect)

  def _draw_road_name(self, rect: rl.Rectangle) -> None:
    name = road_name()
    if not name:
      return
    upcoming = next_road()
    if upcoming == name:
      upcoming = ""
    size = road_text_size()
    bottom_margin = 24
    line_gap = 12
    text_size = measure_text_cached(self._font_medium, name, size)
    name_y = rect.y + rect.height - bottom_margin - text_size.y
    if upcoming:
      label = "Coming up  " + upcoming
      label_size = measure_text_cached(self._font_medium, label, size)
      label_y = rect.y + rect.height - bottom_margin - label_size.y
      name_y = label_y - line_gap - text_size.y
      rl.draw_text_ex(
        self._font_medium, label,
        rl.Vector2(rect.x + (rect.width - label_size.x) / 2, label_y),
        size, 0, COLORS.WHITE_TRANSLUCENT,
      )
    rl.draw_text_ex(self._font_medium, name, rl.Vector2(rect.x + (rect.width - text_size.x) / 2, name_y), size, 0, COLORS.WHITE_TRANSLUCENT)

  def _draw_speed_limit(self, rect: rl.Rectangle) -> None:
    """Posted limit at the top right. Hidden when the saved streets have no speed."""
    limit = road_limit()
    if limit <= 0:
      return
    if ui_state.is_metric:
      limit = int(round(limit / KM_TO_MILE))
    width = UI_CONFIG.set_speed_width_imperial
    height = UI_CONFIG.set_speed_height
    x = rect.x + rect.width - width - 60
    y = rect.y + 45
    sign = rl.Rectangle(x, y, width, height)
    rl.draw_rectangle_rounded(sign, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(sign, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)
    for index, word in enumerate(("SPEED", "LIMIT")):
      word_width = measure_text_cached(self._font_bold, word, 28).x
      rl.draw_text_ex(self._font_bold, word, rl.Vector2(x + (width - word_width) / 2, y + 22 + index * 34), 28, 0, COLORS.WHITE)
    number = str(int(limit))
    number_width = measure_text_cached(self._font_bold, number, 78).x
    rl.draw_text_ex(self._font_bold, number, rl.Vector2(x + (width - number_width) / 2, y + 100), 78, 0, COLORS.WHITE)

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if ui_state.status == UIStatus.ENGAGED:
        max_color = COLORS.ENGAGED
      elif ui_state.status == UIStatus.DISENGAGED:
        max_color = COLORS.DISENGAGED
      elif ui_state.status == UIStatus.OVERRIDE:
        max_color = COLORS.OVERRIDE

    max_text = tr("MAX")
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27),
      FONT_SIZES.max_speed,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
