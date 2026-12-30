from openpilot.common.params import Params
from openpilot.selfdrive.ui.widgets.ssh_key import ssh_key_item
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import ItemAction, ListItem, button_item, toggle_item
from openpilot.selfdrive.navigation.county import county_button, county_detail, start_county_download
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.widgets.keyboard import Keyboard
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.button import BUTTON_BACKGROUND_COLORS, BUTTON_PRESSED_BACKGROUND_COLORS, BUTTON_TEXT_COLOR, ButtonStyle
import raylib_nb as rl

STREET_SIZE_MIN = 30
STREET_SIZE_MAX = 78
STREET_SIZE_STEP = 4

# Description constants
DESCRIPTIONS = {
  'enable_adb': tr_noop(
    "ADB (Android Debug Bridge) allows connecting to your device over USB or over the network. " +
    "See https://docs.comma.ai/how-to/connect-to-comma for more info."
  ),
  'ssh_key': tr_noop(
    "Warning: This grants SSH access to all public keys in your GitHub settings. Never enter a GitHub username " +
    "other than your own. A comma employee will NEVER ask you to add their GitHub username."
  ),
  'alpha_longitudinal': tr_noop(
    "<b>WARNING: openpilot longitudinal control is in alpha for this car and may disable Automatic Emergency Braking (AEB).</b><br><br>" +
    "On this car, openpilot defaults to the car's built-in ACC instead of openpilot's longitudinal control. " +
    "Enable this to switch to openpilot longitudinal control. " +
    "Only available when the truck is off or in park. Changing this setting will restart openpilot if the car is powered on."
  ),
}


class _StepButtons(ItemAction):
  """Minus and plus for a numeric param. The row title shows the value."""

  def __init__(self, on_minus, on_plus):
    super().__init__(width=280, enabled=True)
    self._on_minus = on_minus
    self._on_plus = on_plus
    self._font = gui_app.font(FontWeight.MEDIUM)

  def _render(self, rect):
    gap = 20
    width = (rect.width - gap) / 2
    top = rect.y + (rect.height - 100) / 2
    self._minus = rl.Rectangle(rect.x, top, width, 100)
    self._plus = rl.Rectangle(rect.x + width + gap, top, width, 100)
    mouse = rl.get_mouse_position()
    for box, label in ((self._minus, "-"), (self._plus, "+")):
      pressed = self.is_pressed and rl.check_collision_point_rec(rl.Vector2(mouse.x, mouse.y), box)
      color = BUTTON_PRESSED_BACKGROUND_COLORS[ButtonStyle.PILL] if pressed else BUTTON_BACKGROUND_COLORS[ButtonStyle.PILL]
      rl.draw_rectangle_rounded(box, 1.0, 20, color)
      text_size = measure_text_cached(self._font, label, 48)
      rl.draw_text_ex(
        self._font, label,
        rl.Vector2(box.x + (box.width - text_size.x) / 2, box.y + (box.height - text_size.y) / 2),
        48, 0, BUTTON_TEXT_COLOR[ButtonStyle.PILL],
      )
    return False

  def _handle_mouse_release(self, mouse_pos):
    point = rl.Vector2(mouse_pos.x, mouse_pos.y)
    if rl.check_collision_point_rec(point, getattr(self, "_minus", rl.Rectangle(0, 0, 0, 0))):
      self._on_minus()
    elif rl.check_collision_point_rec(point, getattr(self, "_plus", rl.Rectangle(0, 0, 0, 0))):
      self._on_plus()


class DeveloperLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._is_release = self._params.get_bool("IsReleaseBranch")

    # Build items and keep references for callbacks/state updates
    self._adb_toggle = toggle_item(
      lambda: tr("Enable ADB"),
      description=lambda: tr(DESCRIPTIONS["enable_adb"]),
      initial_state=self._params.get_bool("AdbEnabled"),
      callback=self._on_enable_adb,
      enabled=ui_state.is_offroad,
    )

    # SSH enable toggle + SSH key management
    self._ssh_toggle = toggle_item(
      lambda: tr("Enable SSH"),
      description="",
      initial_state=self._params.get_bool("SshEnabled"),
      callback=self._on_enable_ssh,
    )
    self._ssh_keys = ssh_key_item(lambda: tr("SSH Keys"), description=lambda: tr(DESCRIPTIONS["ssh_key"]))

    self._joystick_toggle = toggle_item(
      lambda: tr("Joystick Debug Mode"),
      description="",
      initial_state=self._params.get_bool("JoystickDebugMode"),
      callback=self._on_joystick_debug_mode,
      enabled=ui_state.is_offroad,
    )

    self._long_maneuver_toggle = toggle_item(
      lambda: tr("Longitudinal Maneuver Mode"),
      description="",
      initial_state=self._params.get_bool("LongitudinalManeuverMode"),
      callback=self._on_long_maneuver_mode,
    )

    self._lat_maneuver_toggle = toggle_item(
      lambda: tr("Lateral Maneuver Mode"),
      description="",
      initial_state=self._params.get_bool("LateralManeuverMode"),
      callback=self._on_lat_maneuver_mode,
    )

    self._alpha_long_toggle = toggle_item(
      lambda: tr("openpilot Longitudinal Control (Alpha)"),
      description=lambda: tr(DESCRIPTIONS["alpha_longitudinal"]),
      initial_state=self._params.get_bool("AlphaLongitudinalEnabled"),
      callback=self._on_alpha_long_enabled,
      enabled=lambda: not ui_state.engaged and self._in_park(),
    )

    self._ui_debug_toggle = toggle_item(
      lambda: tr("UI Debug Mode"),
      description="",
      initial_state=self._params.get_bool("ShowDebugInfo"),
      callback=self._on_enable_ui_debug,
    )
    self._on_enable_ui_debug(self._params.get_bool("ShowDebugInfo"))

    self._brake_hold_toggle = toggle_item(
      lambda: tr("Brake hold (Jeep Only)"),
      description=lambda: tr("After ACC stops the car, it keeps the brake until you press the gas, the brake, or cancel. Off leaves stock ACC alone. Disabled while long is on."),
      initial_state=self._params.get_bool("BrakeHold"),
      callback=self._on_brake_hold,
      enabled=lambda: not self._params.get_bool("AlphaLongitudinalEnabled"),
    )
    self._path_chime_toggle = toggle_item(
      lambda: tr("Green Traffic Light Alert (Beta)"),
      description=lambda: tr("A chime plays when the traffic light you are waiting for turns green and you have no vehicle in front of you."),
      initial_state=self._params.get_bool("PathChime"),
      callback=self._on_path_chime,
    )
    self._reverse_camera_toggle = toggle_item(
      lambda: tr("Driver camera in reverse"),
      description=lambda: tr("Shows the driver camera while the car is in reverse. Off keeps the road camera."),
      initial_state=self._params.get_bool("ReverseCamera"),
      callback=self._on_reverse_camera,
    )
    self._speed_limit_toggle = toggle_item(
      lambda: tr("Speed limit"),
      description=lambda: tr("Shows the posted limit at the top right. Off hides it. Nothing shows until the streets are downloaded."),
      initial_state=self._params.get_bool("SpeedLimit"),
      callback=self._on_speed_limit,
    )
    self._street_names_toggle = toggle_item(
      lambda: tr("Street names"),
      description=lambda: tr("Shows the road name at the bottom of the driving screen. Off hides it."),
      initial_state=self._params.get_bool("StreetNames"),
      callback=self._on_street_names,
    )
    self._street_size_item = ListItem(
      title=lambda: tr("Street name size") + f"   {self._street_size()}",
      description=lambda: tr("Minus makes the street name and Coming up text smaller. Plus makes them larger."),
      action_item=_StepButtons(self._street_size_down, self._street_size_up),
    )
    self._acc_on_start_toggle = toggle_item(
      lambda: tr("ACC on at start"),
      description=lambda: tr("Presses the ACC button at start until ACC is ready. Off leaves the truck alone."),
      initial_state=self._params.get_bool("AccOnStart"),
      callback=self._on_acc_on_start,
    )
    self._aolc_toggle = toggle_item(
      lambda: tr("Always-on steering"),
      description=lambda: tr("Steers while ACC is switched on, even with no speed set. Turns off when ACC is off. Off steers only while ACC is engaged."),
      initial_state=self._params.get_bool("AolcEnabled"),
      callback=self._on_aolc,
    )
    self._eco_level_item = button_item(
      lambda: f"ACC eco level: {['off', 'eco 1', 'eco 2'][self._eco_level()]}",
      lambda: tr("change"),
      description=lambda: tr("Limits how far the set speed may climb above your current speed, and how fast it climbs. Eco 2 restricts both further."),
      callback=self._on_eco_cycle,
    )
    self._eco_gap1_item = ListItem(
      title=lambda: f"Eco 1 gap above speed: {self._jve_num('AccEcoSpeedAhead1', 7):g} mph",
      description=lambda: tr("The most the set speed may sit above your current speed in eco 1."),
      action_item=_StepButtons(lambda: self._jve_step("AccEcoSpeedAhead1", -1, 1, 100, 7),
                               lambda: self._jve_step("AccEcoSpeedAhead1", 1, 1, 100, 7)),
    )
    self._eco_gap2_item = ListItem(
      title=lambda: f"Eco 2 gap above speed: {self._jve_num('AccEcoSpeedAhead2', 5):g} mph",
      description=lambda: tr("The most the set speed may sit above your current speed in eco 2."),
      action_item=_StepButtons(lambda: self._jve_step("AccEcoSpeedAhead2", -1, 1, 100, 5),
                               lambda: self._jve_step("AccEcoSpeedAhead2", 1, 1, 100, 5)),
    )
    self._eco_accel1_item = ListItem(
      title=lambda: f"Eco 1 max accel: {self._jve_num('AccEcoMaxAccel1', 1.5):g} m/s²",
      description=lambda: tr("How quickly the set speed is allowed to climb in eco 1. Lower is gentler."),
      action_item=_StepButtons(lambda: self._jve_step("AccEcoMaxAccel1", -0.1, 0, 2, 1.5),
                               lambda: self._jve_step("AccEcoMaxAccel1", 0.1, 0, 2, 1.5)),
    )
    self._eco_accel2_item = ListItem(
      title=lambda: f"Eco 2 max accel: {self._jve_num('AccEcoMaxAccel2', 1.0):g} m/s²",
      description=lambda: tr("How quickly the set speed is allowed to climb in eco 2. Lower is gentler."),
      action_item=_StepButtons(lambda: self._jve_step("AccEcoMaxAccel2", -0.1, 0, 2, 1.0),
                               lambda: self._jve_step("AccEcoMaxAccel2", 0.1, 0, 2, 1.0)),
    )
    self._slow_curves_toggle = toggle_item(
      lambda: tr("Slow in curves"),
      description=lambda: tr("Slows for the curvature of the road ahead so you do not have to. Off leaves the speed alone."),
      initial_state=self._params.get_bool("SlowInCurves"),
      callback=self._on_slow_curves,
    )
    self._slow_ratio_item = ListItem(
      title=lambda: f"Curve speed ratio: {self._jve_num('SlowInCurvesRatio', 1.0):g}",
      description=lambda: tr("Scales the curve-limited speed. 1.2 goes 20% faster through curves, 0.8 20% slower."),
      action_item=_StepButtons(lambda: self._jve_step("SlowInCurvesRatio", -0.1, 0.1, 2, 1.0),
                               lambda: self._jve_step("SlowInCurvesRatio", 0.1, 0.1, 2, 1.0)),
    )
    self._slow_dropoff_item = ListItem(
      title=lambda: f"Curve speed drop-off: {self._jve_num('SlowInCurvesDropOff', 2.0):g}",
      description=lambda: tr("How quickly the allowed speed drops as the curve tightens. Lower holds more speed in turns."),
      action_item=_StepButtons(lambda: self._jve_step("SlowInCurvesDropOff", -0.1, 1, 3, 2.0),
                               lambda: self._jve_step("SlowInCurvesDropOff", 0.1, 1, 3, 2.0)),
    )
    self._steer_loss_chime_toggle = toggle_item(
      lambda: tr("Steer-loss chime"),
      description=lambda: tr("Plays an alert when the speed is too low to steer. Off stays quiet."),
      initial_state=self._params.get_bool("SteerLossAudioAlert"),
      callback=self._on_steer_loss_chime,
    )
    self._reverse_acc_step_toggle = toggle_item(
      lambda: tr("Reverse ACC +/- steps"),
      description=lambda: tr("A quick tap of the ACC +/- buttons changes the speed by 5 mph. Hold a little longer to change by 1. Off keeps stock."),
      initial_state=self._params.get_bool("ReverseAccButtonStep"),
      callback=self._on_reverse_acc_step,
    )
    self._auto_follow_toggle = toggle_item(
      lambda: tr("Auto follow distance"),
      description=lambda: tr("Picks the gap bars for your speed. Tap the distance buttons to take the gap back by hand; hold to hand it over again."),
      initial_state=self._params.get_bool("AutoFollow"),
      callback=self._on_auto_follow,
    )
    self._af_speed12_item = ListItem(
      title=lambda: f"Auto follow closest gap up to {self._jve_num('AutoFollowSpeed12', 15):g} mph",
      description=lambda: tr("Below this speed the tightest gap is used. Above it, the next gap up."),
      action_item=_StepButtons(lambda: self._jve_step("AutoFollowSpeed12", -5, 0, 300, 15),
                               lambda: self._jve_step("AutoFollowSpeed12", 5, 0, 300, 15)),
    )
    self._af_speed23_item = ListItem(
      title=lambda: f"Auto follow middle gap up to {self._jve_num('AutoFollowSpeed23', 30):g} mph",
      description=lambda: tr("Between the two speeds the second gap is used. Above the second, the third."),
      action_item=_StepButtons(lambda: self._jve_step("AutoFollowSpeed23", -5, 0, 300, 30),
                               lambda: self._jve_step("AutoFollowSpeed23", 5, 0, 300, 30)),
    )
    self._af_speed34_item = ListItem(
      title=lambda: f"Auto follow widest gap above {self._jve_num('AutoFollowSpeed34', 65):g} mph",
      description=lambda: tr("At highway speeds the widest gap is used."),
      action_item=_StepButtons(lambda: self._jve_step("AutoFollowSpeed34", -5, 0, 300, 65),
                               lambda: self._jve_step("AutoFollowSpeed34", 5, 0, 300, 65)),
    )
    self._blindspot_toggle = toggle_item(
      lambda: tr("Blind spot highlight"),
      description=lambda: tr("Draws a red band beside the path when a car is detected alongside you. Off keeps the road clean."),
      initial_state=self._params.get_bool("BlindspotHighlight"),
      callback=self._on_blindspot_highlight,
    )
    self._pid_steering_toggle = toggle_item(
      lambda: tr("PID steering"),
      description=lambda: tr("Uses the legacy PID steering tune instead of torque control. Flip it and compare if your car steers oddly."),
      initial_state=self._params.get_bool("jvePilot.settings.steer.pid"),
      callback=self._on_pid_steering,
    )
    self._low_speed_steer_toggle = toggle_item(
      lambda: tr("Low-speed steering"),
      description=lambda: tr("Keeps steering active below the stock minimum speed, for older electric power steering. Off restores the limit."),
      initial_state=self._params.get_bool("jvePilot.settings.steer.noMinimum"),
      callback=self._on_low_speed_steer,
    )
    self._county_button = button_item(
      lambda: tr("Download this county street name data"),
      county_button,
      description=county_detail,
      callback=self._on_county,
    )

    # MQTT bridge to Home Assistant
    self._mqtt_toggle = toggle_item(
      lambda: tr("MQTT bridge"),
      description=lambda: tr("Publishes car state to Home Assistant over MQTT and accepts lock and remote start commands."),
      initial_state=self._params.get_bool("JveMqttEnabled"),
      callback=self._on_mqtt_enabled,
    )
    self._mqtt_keys = Keyboard(min_text_size=0)
    self._mqtt_pw_keys = Keyboard(min_text_size=0, password_mode=True, show_password_toggle=True)
    self._mqtt_host_item = self._mqtt_field_item(
      "MQTT host", "JveMqttHost", "",
      "Broker host name or URI. A port in the address, like mqtt://192.168.1.10:1883, overrides the port setting.",
    )
    self._mqtt_port_item = self._mqtt_field_item(
      "MQTT port", "JveMqttPort", "1883",
      "Broker port. Default 1883.",
    )
    self._mqtt_user_item = self._mqtt_field_item(
      "MQTT username", "JveMqttUsername", "",
      "Broker username, if the broker needs one.",
    )
    self._mqtt_pass_item = self._mqtt_field_item(
      "MQTT password", "JveMqttPassword", "",
      "Broker password, if the broker needs one.",
      password=True,
    )
    self._mqtt_base_item = self._mqtt_field_item(
      "MQTT base topic", "JveMqttBaseTopic", "jve/pacifica",
      "Topic prefix for state, availability and command topics.",
    )
    self._mqtt_disc_item = self._mqtt_field_item(
      "MQTT discovery prefix", "JveMqttDiscoveryPrefix", "homeassistant",
      "Home Assistant MQTT discovery prefix.",
    )
    self._mqtt_name_item = self._mqtt_field_item(
      "MQTT device name", "JveMqttDeviceName", "Pacifica",
      "Name of the car as a device in Home Assistant.",
    )

    self._scroller = Scroller([
      self._adb_toggle,
      self._ssh_toggle,
      self._ssh_keys,
      self._joystick_toggle,
      self._long_maneuver_toggle,
      self._lat_maneuver_toggle,
      self._alpha_long_toggle,
      self._ui_debug_toggle,
      self._brake_hold_toggle,
      self._path_chime_toggle,
      self._reverse_camera_toggle,
      self._acc_on_start_toggle,
      self._aolc_toggle,
      self._eco_level_item,
      self._eco_gap1_item,
      self._eco_gap2_item,
      self._eco_accel1_item,
      self._eco_accel2_item,
      self._slow_curves_toggle,
      self._slow_ratio_item,
      self._slow_dropoff_item,
      self._steer_loss_chime_toggle,
      self._reverse_acc_step_toggle,
      self._auto_follow_toggle,
      self._af_speed12_item,
      self._af_speed23_item,
      self._af_speed34_item,
      self._blindspot_toggle,
      self._pid_steering_toggle,
      self._low_speed_steer_toggle,
      self._speed_limit_toggle,
      self._street_names_toggle,
      self._street_size_item,
      self._county_button,
      self._mqtt_toggle,
      self._mqtt_host_item,
      self._mqtt_port_item,
      self._mqtt_user_item,
      self._mqtt_pass_item,
      self._mqtt_base_item,
      self._mqtt_disc_item,
      self._mqtt_name_item,
    ], line_separator=True, spacing=0)

    # Toggles should be not available to change in onroad state
    ui_state.add_offroad_transition_callback(self._update_toggles)

  def _render(self, rect):
    self._scroller.render(rect)

  def show_event(self):
    super().show_event()
    self._scroller.show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()

    # Hide non-release toggles on release builds
    # TODO: we can do an onroad cycle, but alpha long toggle requires a deinit function to re-enable radar and not fault
    for item in (self._joystick_toggle, self._long_maneuver_toggle, self._lat_maneuver_toggle):
      item.set_visible(not self._is_release)

    # CP gating
    if ui_state.CP is not None:
      alpha_avail = ui_state.CP.alphaLongitudinalAvailable
      if not alpha_avail:
        self._alpha_long_toggle.set_visible(False)
      else:
        self._alpha_long_toggle.set_visible(True)

      long_man_enabled = ui_state.has_longitudinal_control and ui_state.is_offroad()
      self._long_maneuver_toggle.action_item.set_enabled(long_man_enabled)
      self._lat_maneuver_toggle.action_item.set_enabled(ui_state.is_offroad())
    else:
      self._long_maneuver_toggle.action_item.set_enabled(False)
      self._lat_maneuver_toggle.action_item.set_enabled(False)
      self._alpha_long_toggle.set_visible(True)

    # TODO: make a param control list item so we don't need to manage internal state as much here
    # refresh toggles from params to mirror external changes
    for key, item in (
      ("AdbEnabled", self._adb_toggle),
      ("SshEnabled", self._ssh_toggle),
      ("JoystickDebugMode", self._joystick_toggle),
      ("LongitudinalManeuverMode", self._long_maneuver_toggle),
      ("LateralManeuverMode", self._lat_maneuver_toggle),
      ("AlphaLongitudinalEnabled", self._alpha_long_toggle),
      ("ShowDebugInfo", self._ui_debug_toggle),
      ("BrakeHold", self._brake_hold_toggle),
      ("PathChime", self._path_chime_toggle),
      ("ReverseCamera", self._reverse_camera_toggle),
      ("AccOnStart", self._acc_on_start_toggle),
      ("AolcEnabled", self._aolc_toggle),
      ("SlowInCurves", self._slow_curves_toggle),
      ("SteerLossAudioAlert", self._steer_loss_chime_toggle),
      ("ReverseAccButtonStep", self._reverse_acc_step_toggle),
      ("AutoFollow", self._auto_follow_toggle),
      ("BlindspotHighlight", self._blindspot_toggle),
      ("jvePilot.settings.steer.pid", self._pid_steering_toggle),
      ("jvePilot.settings.steer.noMinimum", self._low_speed_steer_toggle),
      ("SpeedLimit", self._speed_limit_toggle),
      ("StreetNames", self._street_names_toggle),
      ("JveMqttEnabled", self._mqtt_toggle),
    ):
      item.action_item.set_state(self._params.get_bool(key))

  def _on_enable_ui_debug(self, state: bool):
    self._params.put_bool("ShowDebugInfo", state, block=True)
    gui_app.set_show_touches(state)
    gui_app.set_show_fps(state)

  def _on_brake_hold(self, state: bool):
    self._params.put_bool("BrakeHold", state, block=True)

  def _on_path_chime(self, state: bool):
    self._params.put_bool("PathChime", state, block=True)

  def _on_reverse_camera(self, state: bool):
    self._params.put_bool("ReverseCamera", state, block=True)

  def _on_speed_limit(self, state: bool):
    self._params.put_bool("SpeedLimit", state, block=True)

  def _on_street_names(self, state: bool):
    self._params.put_bool("StreetNames", state, block=True)

  def _street_size(self) -> int:
    try:
      size = int(self._params.get("StreetNameSize", return_default=True))
    except (TypeError, ValueError):
      size = 42
    return min(STREET_SIZE_MAX, max(STREET_SIZE_MIN, size))

  def _street_size_down(self):
    self._params.put("StreetNameSize", max(STREET_SIZE_MIN, self._street_size() - STREET_SIZE_STEP), block=True)

  def _street_size_up(self):
    self._params.put("StreetNameSize", min(STREET_SIZE_MAX, self._street_size() + STREET_SIZE_STEP), block=True)

  def _on_acc_on_start(self, state: bool):
    self._params.put_bool("AccOnStart", state, block=True)

  def _jve_num(self, key, default) -> float:
    try:
      return float(self._params.get(key, return_default=True))
    except (TypeError, ValueError):
      return default

  def _jve_step(self, key, delta, lo, hi, default):
    val = min(hi, max(lo, round(self._jve_num(key, default) + delta, 4)))
    self._params.put(key, val, block=True)

  def _eco_level(self) -> int:
    try:
      return int(self._params.get("AccEcoLevel", return_default=True) or 0)
    except (TypeError, ValueError):
      return 0

  def _on_eco_cycle(self):
    self._params.put("AccEcoLevel", (self._eco_level() + 1) % 3, block=True)

  def _on_aolc(self, state: bool):
    self._params.put_bool("AolcEnabled", state, block=True)

  def _on_slow_curves(self, state: bool):
    self._params.put_bool("SlowInCurves", state, block=True)

  def _on_steer_loss_chime(self, state: bool):
    self._params.put_bool("SteerLossAudioAlert", state, block=True)

  def _on_reverse_acc_step(self, state: bool):
    self._params.put_bool("ReverseAccButtonStep", state, block=True)

  def _on_auto_follow(self, state: bool):
    self._params.put_bool("AutoFollow", state, block=True)

  def _on_blindspot_highlight(self, state: bool):
    self._params.put_bool("BlindspotHighlight", state, block=True)

  def _on_pid_steering(self, state: bool):
    self._params.put_bool("jvePilot.settings.steer.pid", state, block=True)

  def _on_low_speed_steer(self, state: bool):
    self._params.put_bool("jvePilot.settings.steer.noMinimum", state, block=True)

  def _on_county(self):
    start_county_download()

  def _on_mqtt_enabled(self, state: bool):
    self._params.put_bool("JveMqttEnabled", state, block=True)

  def _mqtt_raw(self, key) -> str:
    try:
      val = self._params.get(key, return_default=True)
      return "" if val is None else str(val)
    except Exception:
      return ""

  def _mqtt_val(self, key, default) -> str:
    val = self._mqtt_raw(key).strip()
    return val if val else default

  def _mqtt_field_item(self, title, key, default, desc, password=False):
    item = button_item(
      lambda: tr(title),
      lambda: tr("edit"),
      description=lambda: tr(desc),
      callback=lambda: self._edit_mqtt_field(title, key, default, password),
    )
    if password:
      item.action_item.set_value(
        lambda: "••••" if self._mqtt_raw(key) else tr("not set")
      )
    else:
      item.action_item.set_value(lambda: self._mqtt_val(key, default) or tr("not set"))
    return item

  def _edit_mqtt_field(self, title, key, default, password=False):
    kb = self._mqtt_pw_keys if password else self._mqtt_keys
    kb.clear()
    kb.set_text(self._mqtt_raw(key).strip() or default)
    kb.set_title(tr("Enter ") + tr(title))

    def on_result(result):
      if result != DialogResult.CONFIRM:
        return
      val = kb.text.strip()
      if key == "JveMqttPort":
        try:
          port = int(val) if val else int(default)
          if not 1 <= port <= 65535:
            raise ValueError
        except ValueError:
          return
        self._params.put(key, port, block=True)
      else:
        self._params.put(key, val, block=True)

    kb.set_callback(on_result)
    gui_app.push_widget(kb)

  def _on_enable_adb(self, state: bool):
    self._params.put_bool("AdbEnabled", state, block=True)

  def _on_enable_ssh(self, state: bool):
    self._params.put_bool("SshEnabled", state, block=True)

  def _on_joystick_debug_mode(self, state: bool):
    self._params.put_bool("JoystickDebugMode", state, block=True)
    self._params.put_bool("LongitudinalManeuverMode", False, block=True)
    self._long_maneuver_toggle.action_item.set_state(False)
    self._params.put_bool("LateralManeuverMode", False, block=True)
    self._lat_maneuver_toggle.action_item.set_state(False)

  def _on_long_maneuver_mode(self, state: bool):
    self._params.put_bool("LongitudinalManeuverMode", state, block=True)
    self._params.put_bool("JoystickDebugMode", False, block=True)
    self._joystick_toggle.action_item.set_state(False)
    self._params.put_bool("LateralManeuverMode", False, block=True)
    self._lat_maneuver_toggle.action_item.set_state(False)

  def _on_lat_maneuver_mode(self, state: bool):
    self._params.put_bool("LateralManeuverMode", state, block=True)
    self._params.put_bool("JoystickDebugMode", False, block=True)
    self._joystick_toggle.action_item.set_state(False)
    self._params.put_bool("LongitudinalManeuverMode", False, block=True)
    self._long_maneuver_toggle.action_item.set_state(False)

  def _in_park(self) -> bool:
    # Truck off: allow the toggle. Truck on: only in park.
    if not ui_state.started:
      return True
    try:
      gear = ui_state.sm["carState"].gearShifter
      raw = getattr(gear, "raw", gear)
      if int(raw) == 1:
        return True
      return str(gear).rsplit(".", 1)[-1].lower() == "park"
    except Exception:
      return True

  def _on_alpha_long_enabled(self, state: bool):
    if state and not self._in_park():
      self._alpha_long_toggle.action_item.set_state(False)
      return
    if state:
      def confirm_callback(result: DialogResult):
        if result == DialogResult.CONFIRM:
          self._params.put_bool("AlphaLongitudinalEnabled", True, block=True)
          self._params.put_bool("OnroadCycleRequested", True, block=True)
          self._update_toggles()
        else:
          self._alpha_long_toggle.action_item.set_state(False)

      # show confirmation dialog
      content = (f"<h1>{self._alpha_long_toggle.title}</h1><br>" +
                 f"<p>{self._alpha_long_toggle.description}</p>")

      dlg = ConfirmDialog(content, tr("Enable"), rich=True, callback=confirm_callback)
      gui_app.push_widget(dlg)

    else:
      self._params.put_bool("AlphaLongitudinalEnabled", False, block=True)
      self._params.put_bool("OnroadCycleRequested", True, block=True)
      self._update_toggles()
