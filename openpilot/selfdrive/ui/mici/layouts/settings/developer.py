import re
import time
from collections.abc import Callable
from openpilot.selfdrive.navigation.county import county_button, county_detail, start_county_download
from openpilot.common.time_helpers import system_time_valid
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigToggle, BigParamControl, BigCircleParamControl, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog, BigInputDialog, BigConfirmationCircleButton, SettingDescriptionDialog
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.widgets.ssh_key import SshKeyFetcher

STREET_SIZE_MIN = 30
STREET_SIZE_MAX = 78
STREET_SIZE_STEP = 4


def _gear_is(name: str, value: int) -> bool:
  gear = ui_state.sm["carState"].gearShifter
  raw = getattr(gear, "raw", gear)
  try:
    return int(raw) == value
  except (TypeError, ValueError):
    return str(gear).rsplit(".", 1)[-1].lower() == name


class AlphaLongConfirmPage(NavScroller):
  def __init__(self, on_confirm: Callable[[], None]):
    super().__init__()

    accept = BigConfirmationCircleButton("enable alpha\nlongitudinal",
                                         gui_app.texture("icons_mici/setup/driver_monitoring/dm_check.png", 64, 64),
                                         lambda: self.dismiss(on_confirm))

    self._scroller.add_widgets([
      GreyBigButton("enabling alpha longitudinal", "scroll to continue",
                    gui_app.texture("icons_mici/setup/warning.png", 64, 64)),
      GreyBigButton("", "WARNING: alpha longitudinal control may disable Automatic Emergency Braking (AEB)"),
      GreyBigButton("", "On this car, openpilot defaults to the stock system's built-in ACC."),
      GreyBigButton("", "Enabling this will switch to openpilot longitudinal control."),
      accept,
    ])


class DeveloperLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._ssh_fetcher = SshKeyFetcher(ui_state.params)

    def github_username_callback(username: str):
      if username:
        self._ssh_keys_btn.set_value("loading...")
        self._ssh_keys_btn.set_enabled(False)

        def on_response(error):
          self._ssh_keys_btn.set_enabled(True)
          if error is None:
            self._ssh_keys_btn.set_value(username)
          else:
            self._ssh_keys_btn.set_value(ui_state.params.get("GithubUsername") or "not set")
            gui_app.push_widget(BigDialog("", error))

        self._ssh_fetcher.fetch(username, on_response)
      else:
        self._ssh_fetcher.clear()
        self._ssh_keys_btn.set_value("not set")

    def ssh_keys_callback():
      github_username = ui_state.params.get("GithubUsername") or ""
      dlg = BigInputDialog("enter GitHub username...", github_username, minimum_length=0, confirm_callback=github_username_callback)
      if not system_time_valid():
        dlg = BigDialog("", "Please connect to Wi-Fi to fetch your key.")
        gui_app.push_widget(dlg)
        return
      gui_app.push_widget(dlg)

    txt_ssh = gui_app.texture("icons_mici/settings/developer/ssh.png", 56, 64)
    github_username = ui_state.params.get("GithubUsername") or ""
    self._ssh_keys_btn = BigButton("ssh keys", "not set" if not github_username else github_username, icon=txt_ssh,
                                   description="Grant SSH access to all public keys in your GitHub settings. Only enter your own username.")
    self._ssh_keys_btn.set_click_callback(ssh_keys_callback)

    # adb, ssh, ssh keys, debug mode, joystick debug mode, longitudinal maneuver mode, ip address
    # ******** Main Scroller ********
    self._adb_toggle = BigCircleParamControl(gui_app.texture("icons_mici/adb_short.png", 82, 82), "AdbEnabled", icon_offset=(0, 12),
                                             description="Use Android Debug Bridge (ADB) over USB or the network.", title="enable ADB")
    self._ssh_toggle = BigCircleParamControl(gui_app.texture("icons_mici/ssh_short.png", 82, 82), "SshEnabled", icon_offset=(0, 12),
                                             description="Access the device remotely using your SSH keys.", title="enable SSH")
    self._joystick_toggle = BigToggle("joystick debug\nmode", initial_state=ui_state.params.get_bool("JoystickDebugMode"),
                                      toggle_callback=self._on_joystick_debug_mode, description="Control the car with a joystick for debugging.")
    self._long_maneuver_toggle = BigToggle("longitudinal maneuver mode", initial_state=ui_state.params.get_bool("LongitudinalManeuverMode"),
                                           toggle_callback=self._on_long_maneuver_mode,
                                           description="Run longitudinal maneuvers for testing gas and brake control.")
    self._lat_maneuver_toggle = BigToggle("lateral maneuver mode", initial_state=ui_state.params.get_bool("LateralManeuverMode"),
                                          toggle_callback=self._on_lat_maneuver_mode,
                                          description="Run lateral maneuvers for testing steering control.")
    self._alpha_long_toggle = BigToggle("alpha longitudinal", initial_state=ui_state.params.get_bool("AlphaLongitudinalEnabled"),
                                        toggle_callback=self._on_alpha_long_enabled,
                                        description="Use alpha openpilot longitudinal control instead of stock ACC. This may disable Automatic Emergency " +
                                                    "Braking (AEB). Only available when the car is off or in park.")
    self._navigation_toggle = BigParamControl("navigation (alpha)", "NavigationEnabled",
                                              description="Turn-by-turn navigation with a route map. Set a destination from comma connect.")
    self._debug_mode_toggle = BigParamControl("ui debug mode", "ShowDebugInfo",
                                              toggle_callback=lambda checked: (gui_app.set_show_touches(checked), gui_app.set_show_fps(checked)),
                                              description="Show touch locations and the UI frame rate.")

    # jvePilot settings
    self._long_on = ui_state.params.get_bool("AlphaLongitudinalEnabled")
    self._brake_hold_toggle = BigParamControl("brake hold (Jeep only)", "BrakeHold",
                                              description="After ACC stops the car, it keeps the brake until you press the gas, the brake, or cancel. " +
                                                          "Off leaves stock ACC alone. Disabled while long is on.")
    self._brake_hold_toggle.set_enabled(lambda: not self._long_on)
    self._path_chime_toggle = BigParamControl("green light alert (beta)", "PathChime",
                                              description="A chime plays when the traffic light you are waiting for turns green and you have no " +
                                                          "vehicle in front of you.")
    self._reverse_camera_toggle = BigParamControl("driver camera in reverse", "ReverseCamera",
                                                  description="Shows the driver camera while the car is in reverse. Off keeps the road camera.")
    self._acc_on_start_toggle = BigParamControl("ACC on at start", "AccOnStart",
                                                description="Presses the ACC button at start until ACC is ready. Off leaves the car alone.")
    self._speed_limit_toggle = BigParamControl("speed limit", "SpeedLimit",
                                               description="Shows the posted limit at the top right. Off hides it. Nothing shows until the streets " +
                                                           "are downloaded.")
    self._street_names_toggle = BigParamControl("street names", "StreetNames",
                                                description="Shows the road name near the bottom of the driving screen. Off hides it.")
    self._street_smaller_btn = BigButton("street text -", " ", description="Makes the street name and Coming up text smaller.")
    self._street_smaller_btn.set_click_callback(lambda: self._change_street_size(-STREET_SIZE_STEP))
    self._street_larger_btn = BigButton("street text +", " ", description="Makes the street name and Coming up text larger.")
    self._street_larger_btn.set_click_callback(lambda: self._change_street_size(STREET_SIZE_STEP))
    self._show_street_size()
    self._county_checked = 0.0
    self._county_btn = BigButton("street data", "download")
    self._county_btn.set_click_callback(self._on_county)
    self._county_btn.set_long_press_callback(lambda: gui_app.push_widget(SettingDescriptionDialog("street data", county_detail())))

    self._scroller.add_widgets([
      self._adb_toggle,
      self._ssh_toggle,
      self._ssh_keys_btn,
      self._joystick_toggle,
      self._long_maneuver_toggle,
      self._lat_maneuver_toggle,
      self._alpha_long_toggle,
      self._debug_mode_toggle,
      self._navigation_toggle,
      self._brake_hold_toggle,
      self._path_chime_toggle,
      self._reverse_camera_toggle,
      self._acc_on_start_toggle,
      self._speed_limit_toggle,
      self._street_names_toggle,
      self._street_smaller_btn,
      self._street_larger_btn,
      self._county_btn,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("AdbEnabled", self._adb_toggle),
      ("SshEnabled", self._ssh_toggle),
      ("JoystickDebugMode", self._joystick_toggle),
      ("LongitudinalManeuverMode", self._long_maneuver_toggle),
      ("LateralManeuverMode", self._lat_maneuver_toggle),
      ("AlphaLongitudinalEnabled", self._alpha_long_toggle),
      ("ShowDebugInfo", self._debug_mode_toggle),
      ("NavigationEnabled", self._navigation_toggle),
      ("BrakeHold", self._brake_hold_toggle),
      ("PathChime", self._path_chime_toggle),
      ("ReverseCamera", self._reverse_camera_toggle),
      ("AccOnStart", self._acc_on_start_toggle),
      ("SpeedLimit", self._speed_limit_toggle),
      ("StreetNames", self._street_names_toggle),
    )
    onroad_blocked_toggles = (self._adb_toggle, self._joystick_toggle)
    release_blocked_toggles = (self._joystick_toggle, self._long_maneuver_toggle, self._lat_maneuver_toggle, self._navigation_toggle)
    engaged_blocked_toggles = (self._long_maneuver_toggle, self._lat_maneuver_toggle)

    # Hide non-release toggles on release builds
    for item in release_blocked_toggles:
      item.set_visible(not ui_state.is_release)

    # Disable toggles that require offroad
    for item in onroad_blocked_toggles:
      item.set_enabled(lambda: ui_state.is_offroad())

    # Disable toggles that require not engaged
    for item in engaged_blocked_toggles:
      item.set_enabled(lambda: not ui_state.engaged)
    self._alpha_long_toggle.set_enabled(lambda: not ui_state.engaged and self._in_park())

    # Set initial state
    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_offroad_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()
    self._ssh_fetcher.update()
    if time.monotonic() - self._county_checked > 0.5:
      self._show_county()

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()

    # CP gating
    if ui_state.CP is not None:
      alpha_avail = ui_state.CP.alphaLongitudinalAvailable
      if not alpha_avail:
        self._alpha_long_toggle.set_visible(False)
      else:
        self._alpha_long_toggle.set_visible(True)

      long_man_enabled = ui_state.has_longitudinal_control and ui_state.is_offroad()
      self._long_maneuver_toggle.set_enabled(long_man_enabled)
      self._lat_maneuver_toggle.set_enabled(ui_state.is_offroad())
    else:
      self._long_maneuver_toggle.set_enabled(False)
      self._lat_maneuver_toggle.set_enabled(False)
      self._alpha_long_toggle.set_visible(True)

    self._long_on = ui_state.params.get_bool("AlphaLongitudinalEnabled")
    self._show_street_size()
    self._show_county()

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))

  def _on_joystick_debug_mode(self, state: bool):
    ui_state.params.put_bool("JoystickDebugMode", state, block=True)
    ui_state.params.put_bool("LongitudinalManeuverMode", False, block=True)
    self._long_maneuver_toggle.set_checked(False)
    ui_state.params.put_bool("LateralManeuverMode", False, block=True)
    self._lat_maneuver_toggle.set_checked(False)

  def _on_long_maneuver_mode(self, state: bool):
    ui_state.params.put_bool("LongitudinalManeuverMode", state, block=True)
    ui_state.params.put_bool("JoystickDebugMode", False, block=True)
    self._joystick_toggle.set_checked(False)
    ui_state.params.put_bool("LateralManeuverMode", False, block=True)
    self._lat_maneuver_toggle.set_checked(False)
    restart_needed_callback()

  def _on_lat_maneuver_mode(self, state: bool):
    ui_state.params.put_bool("LateralManeuverMode", state, block=True)
    ui_state.params.put_bool("JoystickDebugMode", False, block=True)
    self._joystick_toggle.set_checked(False)
    ui_state.params.put_bool("LongitudinalManeuverMode", False, block=True)
    self._long_maneuver_toggle.set_checked(False)
    restart_needed_callback()

  def _street_size(self) -> int:
    try:
      size = int(ui_state.params.get("StreetNameSize", return_default=True))
    except (TypeError, ValueError):
      size = 42
    return min(STREET_SIZE_MAX, max(STREET_SIZE_MIN, size))

  def _show_street_size(self):
    value = f"size {self._street_size()}"
    self._street_smaller_btn.set_value(value)
    self._street_larger_btn.set_value(value)

  def _change_street_size(self, step: int):
    ui_state.params.put("StreetNameSize", min(STREET_SIZE_MAX, max(STREET_SIZE_MIN, self._street_size() + step)), block=True)
    self._show_street_size()

  def _show_county(self):
    self._county_checked = time.monotonic()
    try:
      state = county_button().lower()
      count = re.search(r"(\d+ of \d+)", county_detail())
      if count and state.startswith("saving"):
        state = "saving " + count.group(1)
    except Exception:
      state = "download"
    if state != self._county_btn.get_value():
      self._county_btn.set_value(state)

  def _on_county(self):
    start_county_download()
    self._show_county()

  def _in_park(self) -> bool:
    # Car off: allow the toggle. Car on: only in park.
    if not ui_state.started:
      return True
    try:
      return _gear_is("park", 1)
    except Exception:
      return True

  def _on_alpha_long_enabled(self, state: bool):
    def do_toggle(_state: bool):
      if _state and not self._in_park():
        self._update_toggles()
        return
      ui_state.params.put_bool("AlphaLongitudinalEnabled", _state, block=True)
      restart_needed_callback()
      self._update_toggles()

    if state and not self._in_park():
      self._alpha_long_toggle.set_checked(False)
      return
    if state:
      # Don't show enabled state until confirm
      self._alpha_long_toggle.set_checked(False)
      gui_app.push_widget(AlphaLongConfirmPage(lambda: do_toggle(True)))
    else:
      do_toggle(False)
