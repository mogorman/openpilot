# Long off: the 1.0 stock ACC path, unchanged from before long was merged.
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import CAR, RAM_CARS, CarControllerParams, ChryslerFlags
from opendbc.car.interfaces import CarControllerBase
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from jvePilot.jve_math import curve_limit_speed, eco_cap, follow_bar_target, tap_gap_multiplier

GearShifter = structs.CarState.GearShifter

# Same Chrysler brake message. Ram is not included.
_BRAKE_HOLD_CARS = {
  CAR.JEEP_GRAND_CHEROKEE,
  CAR.JEEP_GRAND_CHEROKEE_2019,
  CAR.CHRYSLER_PACIFICA_2018,
  CAR.CHRYSLER_PACIFICA_2018_HYBRID,
  CAR.CHRYSLER_PACIFICA_2019_HYBRID,
  CAR.CHRYSLER_PACIFICA_2020,
}

# Beta Jeep ramp: 6 counts, every frame, under 45 mph. Highway keeps the stock rate.
_JEEP_RAMP = {
  CAR.JEEP_GRAND_CHEROKEE,
  CAR.JEEP_GRAND_CHEROKEE_2019,
  CAR.CHRYSLER_PACIFICA_2018,
  CAR.CHRYSLER_PACIFICA_2018_HYBRID,
  CAR.CHRYSLER_PACIFICA_2019_HYBRID,
  CAR.CHRYSLER_PACIFICA_2020,
}

# Pacifica EPS blocks LKAS under 39. The white panda only lies about speed
# when it sees the active bit. Force that bit under 39 so always-on steers
# without a set speed, same as the Jeep.
_PACIFICA = {
  CAR.CHRYSLER_PACIFICA_2018,
  CAR.CHRYSLER_PACIFICA_2018_HYBRID,
  CAR.CHRYSLER_PACIFICA_2019_HYBRID,
  CAR.CHRYSLER_PACIFICA_2020,
}
# Chrysler reports Drive as low. Accept both.
_DRIVE_GEARS = (GearShifter.drive, GearShifter.low)

JVE_CITY_SPEED = 20.0

# 2 mph. Below this, LKAS stays off so the wheel is light while creeping.
JVE_CRAWL_SPEED = 2.0 * 0.44704
# Parking-lot turn: under 8 mph with the wheel already well off center.
JVE_PARK_SPEED = 8.0 * 0.44704
JVE_PARK_ANGLE = 45.0
JVE_HARD_ANGLE = 180.0
# First 5 seconds at 100 Hz. Same window the beta used to tap ACC On.
JVE_ACC_ON_FRAMES = 500
# EPS faults if the control bit rises the same frame torque appears.
JVE_BIT_DELAY = 70
JVE_ACC_MIN_SPEED = 5.0
JVE_ACC_MAX_DROP = 8.9     # m/s, 20 mph under current speed
JVE_ACC_TAP_GAP = 0.6      # s, normal 1 mph tap interval (~1.67 mph/s)
JVE_ACC_FAST_DECEL_GAP = 0.3  # s, faster 1 mph tap interval when braking > 3 mph over target (~3.3 mph/s)
JVE_ACC_FAST_DECEL_ERR = 3.0 * CV.MPH_TO_MS
JVE_SPEED_TOL = 0.22       # m/s, half of 1 mph (0.447 m/s) so ACC reaches exact set speed without hunting
JVE_MODEL_HORIZON_N = 17   # first 17 points of ModelConstants.T_IDXS (0..2.5 s)
JVE_ACC_PERSONALITY_CAP = {
  log.LongitudinalPersonality.aggressive: 16.0 * CV.MPH_TO_MS,
  log.LongitudinalPersonality.standard: 8.0 * CV.MPH_TO_MS,
  log.LongitudinalPersonality.relaxed: 4.0 * CV.MPH_TO_MS,
}
JVE_EXTEND_FUTURE_ACCEL = 10 * CV.MPH_TO_MS
JVE_MAX_FUTURE_DECEL = 6 * CV.MPH_TO_MS
# Old beta's long-press threshold for the ACC +/- buttons (CRUISE_LONG_PRESS).
JVE_BUTTON_LONG_PRESS_FRAMES = 50
# Minimum frames between two auto-follow gap presses.
JVE_AF_PRESS_GAP_FRAMES = 50
# Keyless hub fob frames, byte for byte as captured from the real fob.
# The door and gate pulses carry no open-vs-close direction: the same
# payload goes out either way, so one entry per physical button.
JVE_LOCK_BYTES = {
  "lock": b"\x21\x00\x00\x88\x00\x00",
  "unlock": b"\x23\x00\x00\x88\x00\x00",
  "rear_gate": b"\x25\x00\x00\x88\x00\x00",
  "driver_door": b"\x26\x00\x00\x88\x00\x00",
  "passenger_door": b"\x27\x00\x00\x88\x00\x00",
  "remote_start": b"\x69\x00\x00\x80\x00\x00",
  "remote_stop": b"\x6a\x00\x00\x80\x00\x00",
}
JVE_LOCK_BURST = 8
JVE_LOCK_MAX_SPEED = 0.5   # m/s, doors only move near standstill


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0

    self.hud_count = 0
    self.next_lkas_control_change = 0
    self.lkas_control_bit_prev = False
    self.last_button_counter = -1
    self._acc_on_start = True
    self._lkas_disabled = False
    self._params = Params()
    try:
      self._acc_on_start = bool(self._params.get("AccOnStart", return_default=True))
    except Exception:
      self._acc_on_start = True
    try:
      self._lkas_disabled = bool(self._params.get_bool("LkasDisabled"))
    except Exception:
      self._lkas_disabled = False
    self.auto_enable_acc = self._acc_on_start and not self._lkas_disabled
    self._cal_sm = None
    self._cal_status = None
    self._cal_failed = False
    self._long_sm = None

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self._steer_step = self.params.STEER_STEP
    self._steer_up = self.params.STEER_DELTA_UP
    self._steer_down = self.params.STEER_DELTA_DOWN
    self.brake_hold_decel = 0.0
    self.last_das_3_counter = -1
    self._brake_hold_on = None
    self._param_checks = 0
    self._is_metric = False
    self._personality = log.LongitudinalPersonality.standard
    self.last_target = 0.0
    self._target_smooth = None
    self._acc_tap_frame = -1000
    self._prev_up = False
    self._prev_down = False
    self._up_press_frame = -1000
    self._down_press_frame = -1000
    self._aolc = True
    self._eco_level = 0
    self._eco_speed_ahead = [7.0, 5.0]
    self._eco_max_accel = [1.0, 1.5]
    self._slow_curves = False
    self._slow_ratio = 1.0
    self._slow_dropoff = 2.0
    self._step_flip = False
    self._auto_follow = False
    self._af_speeds = [15 * CV.MPH_TO_MS, 30 * CV.MPH_TO_MS, 65 * CV.MPH_TO_MS]
    self._af_last_press = -1000
    self._dist_prev = False
    self._dist_press_frame = -1000
    self._curv = 0.0
    self._lkas_button_prev = False
    self._acc_on_until = JVE_ACC_ON_FRAMES
    self._older_eps = not (CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED)
    self._lock_cmd = ""
    self._lock_frames = 0
    self._hvac_level = 0
    self._hvac_frames = 0

  def _calibration_done(self):
    """LKAS stays off only while 1.0 reports the camera is not calibrated."""
    if self._cal_failed:
      return True
    if self._cal_sm is None:
      try:
        self._cal_status = log.ExtrinsicsCalibration.Status.calibrated
        self._cal_sm = messaging.SubMaster(['extrinsicsCalibration'])
      except Exception:
        self._cal_failed = True
        return True
    try:
      self._cal_sm.update(0)
      if self._cal_sm.seen['extrinsicsCalibration']:
        return self._cal_sm['extrinsicsCalibration'].calStatus == self._cal_status
    except Exception:
      self._cal_failed = True
      return True
    return True

  def _pacifica_under_39(self, CS):
    """Pacifica only. Under 39 the white panda must see the active bit
    or the EPS rejects torque. Force it while ACC is on without a set speed."""
    if not CS.out.cruiseState.available:
      return False
    if self.CP.carFingerprint not in _PACIFICA:
      return False
    if CS.out.vEgo >= self.CP.minSteerSpeed:
      return False
    if CS.out.gearShifter not in _DRIVE_GEARS:
      return False
    return True

  def _has_white_panda(self):
    """White Panda is spliced into the steering harness. It sends 0x4FF. It is not a USB device."""
    if getattr(self, "_wp_seen", False):
      return True
    if getattr(self, "_wp_frame", -1) == self.frame:
      return False
    self._wp_frame = self.frame
    try:
      if getattr(self, "_wp_sm", None) is None:
        self._wp_sm = messaging.SubMaster(["can"])
      self._wp_sm.update(0)
      if self._wp_sm.seen["can"]:
        for msg in self._wp_sm["can"]:
          if msg.address == 0x4FF:
            self._wp_seen = True
            return True
    except Exception:
      return False
    return False

  def read_target_params(self):
    try:
      self._param_checks += 1
      if self._param_checks % 20 != 1:
        return
      p = self._params
      self._is_metric = p.get_bool("IsMetric")
      self._personality = p.get("LongitudinalPersonality", return_default=True)
      self._aolc = p.get_bool("AolcEnabled")
      self._eco_level = int(p.get("AccEcoLevel", return_default=True) or 0)
      self._eco_speed_ahead = [float(p.get("AccEcoSpeedAhead1", return_default=True)),
                               float(p.get("AccEcoSpeedAhead2", return_default=True))]
      self._eco_max_accel = [float(p.get("AccEcoMaxAccel1", return_default=True)),
                             float(p.get("AccEcoMaxAccel2", return_default=True))]
      self._slow_curves = p.get_bool("SlowInCurves")
      self._slow_ratio = float(p.get("SlowInCurvesRatio", return_default=True))
      self._slow_dropoff = float(p.get("SlowInCurvesDropOff", return_default=True))
      self._step_flip = p.get_bool("ReverseAccButtonStep")
      self._auto_follow = p.get_bool("AutoFollow")
      self._af_speeds = [int(p.get("AutoFollowSpeed12", return_default=True) or 15) * CV.MPH_TO_MS,
                         int(p.get("AutoFollowSpeed23", return_default=True) or 30) * CV.MPH_TO_MS,
                         int(p.get("AutoFollowSpeed34", return_default=True) or 65) * CV.MPH_TO_MS]
      # Lock commands are polled here but only acted on near standstill, in update().
      cmd = (p.get("JveLockCommand", return_default=True) or "").strip().lower()
      if cmd in JVE_LOCK_BYTES:
        p.remove("JveLockCommand")
        self._lock_cmd = cmd
        self._lock_frames = JVE_LOCK_BURST
      elif cmd.startswith("fan") and cmd[3:].isdigit() and int(cmd[3:]) < 6:
        # Experimental blower probe: 0x3CE is the captured HVAC level frame.
        p.remove("JveLockCommand")
        self._hvac_level = int(cmd[3:])
        self._hvac_frames = JVE_LOCK_BURST
    except Exception:
      pass

  def _model_target_speed(self):
    """Target speed (m/s) from near-term modelV2 (0..2.5 s) blended with longitudinalPlan.aTarget."""
    try:
      if self._long_sm is None:
        self._long_sm = messaging.SubMaster(['longitudinalPlan', 'modelV2', 'controlsState'])
      self._long_sm.update(0)
      if not self._long_sm.seen['modelV2']:
        return None
      self._curv = abs(float(self._long_sm['controlsState'].desiredCurvature)) \
        if self._long_sm.seen['controlsState'] else 0.0
      model = self._long_sm['modelV2']
      speeds = list(model.velocity.x)[:JVE_MODEL_HORIZON_N]
      accels = list(model.acceleration.x)[:JVE_MODEL_HORIZON_N]
      if not len(speeds) or not len(accels):
        return None
      mean_speed = float(sum(speeds) / len(speeds))
      mean_accel = float(sum(accels) / len(accels))
      if self._long_sm.seen['longitudinalPlan']:
        lp = self._long_sm['longitudinalPlan']
        if bool(lp.shouldStop):
          self._target_smooth = 0.0
          self.last_target = 0.0
          return 0.0
        if lp.longitudinalPlanSource == log.LongitudinalPlan.LongitudinalPlanSource.cruise:
          self._target_smooth = None
          return None
        a_target = float(lp.aTarget)
        accel = min(mean_accel, a_target) if (a_target < 0.0 or mean_accel < -0.2) else max(mean_accel, a_target)
      else:
        if bool(model.action.shouldStop):
          self._target_smooth = 0.0
          self.last_target = 0.0
          return 0.0
        accel = mean_accel
      extend_future = max(-JVE_MAX_FUTURE_DECEL, min(accel * 4.0, JVE_EXTEND_FUTURE_ACCEL))
      return self.acc_hysteresis(mean_speed + extend_future + CV.KPH_TO_MS / 2)
    except Exception:
      return None

  def acc_hysteresis(self, new_target):
    if self._target_smooth is None:
      self._target_smooth = new_target
    else:
      self._target_smooth = 0.2 * new_target + 0.8 * self._target_smooth
    smoothed = self._target_smooth
    if smoothed > self.last_target + 0.25 * CV.MPH_TO_MS:
      self.last_target = smoothed
    elif smoothed < self.last_target - 0.75 * CV.MPH_TO_MS:
      self.last_target = smoothed

    return self.last_target

  def _track_set_buttons(self, CS):
    """Remember a finger on the set buttons so ACC speed tracking does not fight it.
    With the step flip on, a short tap becomes a 5 mph jump like the old beta."""
    up = bool(getattr(CS, "acc_set_up", False))
    down = bool(getattr(CS, "acc_set_down", False))
    if up and not self._prev_up:
      self._up_press_frame = self.frame
    if down and not self._prev_down:
      self._down_press_frame = self.frame
    if self._step_flip and (self._prev_up or self._prev_down) and not (up or down):
      pressed_at = [f for f in (self._up_press_frame if self._prev_up else None,
                                self._down_press_frame if self._prev_down else None) if f is not None]
      held = self.frame - min(pressed_at)
      # The driver's own tap already moved 1 mph; add four more.
      self._acc_burst = 4 if held < JVE_BUTTON_LONG_PRESS_FRAMES else 0
      self._acc_burst_down = self._prev_down
    self._prev_up = up
    self._prev_down = down
    # Distance buttons: a quick tap takes the gap back by hand, a hold hands it
    # to auto follow again, same as the old beta.
    dist_now = bool(getattr(CS, "acc_dist_inc", False)) or bool(getattr(CS, "acc_dist_dec", False))
    if dist_now and not self._dist_prev:
      self._dist_press_frame = self.frame
    if self._dist_prev and not dist_now:
      held = self.frame - self._dist_press_frame
      self._auto_follow = held >= JVE_BUTTON_LONG_PRESS_FRAMES
      try:
        self._params.put_bool("AutoFollow", self._auto_follow)
      except Exception:
        pass
    self._dist_prev = dist_now

  def _steer_switch(self, CS):
    """Dash LKAS button toggles comma steering and ACC, and is remembered."""
    try:
      pressed = bool(getattr(CS, "lkas_button", False))
      if pressed and not self._lkas_button_prev:
        self._lkas_disabled = not self._lkas_disabled
        self._params.put_bool("LkasDisabled", self._lkas_disabled)
        self.auto_enable_acc = self._acc_on_start and not self._lkas_disabled
        if self.auto_enable_acc:
          self._acc_on_until = self.frame + JVE_ACC_ON_FRAMES
      self._lkas_button_prev = pressed
    except Exception:
      pass

  def update(self, CC, CS, now_nanos):
    can_sends = []
    self.read_target_params()
    self._track_set_buttons(CS)
    self._steer_switch(CS)

    # Pending lock command. Waits for a stop rather than firing mid-drive;
    # a new command simply replaces the old one.
    if self._lock_frames > 0 and (CS.out.standstill or CS.out.vEgo < JVE_LOCK_MAX_SPEED):
      self._lock_frames -= 1
      can_sends.append((0x1C0, JVE_LOCK_BYTES[self._lock_cmd], 0))

    # Experimental blower probe, same standstill gate. Byte 0 is the level;
    # the tail matches the captured idle frame.
    if self._hvac_frames > 0 and (CS.out.standstill or CS.out.vEgo < JVE_LOCK_MAX_SPEED):
      self._hvac_frames -= 1
      can_sends.append((0x3CE, bytes([self._hvac_level, 0x0F, 0x64, 0x64, 0x7F]), 0))

    relax = self._relax_wheel(CS)
    # latActive is what actually carries the path torque. The control bit alone
    # only makes this EPS stiff, which is the heavy wheel that does not follow.
    lat = bool(CC.latActive) and self._calibration_done() and not relax and not self._lkas_disabled
    # No white panda: drop lat under 39 so the EPS does not fault. Stock behavior.
    if not self._has_white_panda() and CS.out.vEgo < self.CP.minSteerSpeed:
      lat = False
    # Pacifica under 39: keep the white panda lying so always-on steers
    # without a set speed. Same idea as the Jeep, which has no 39 block.
    # Gated on AOLC so turning always-on steering off really turns it off.
    wp_active = lat or (self._aolc and not self._lkas_disabled and self._pacifica_under_39(CS)
                        and self._has_white_panda() and self._calibration_done() and not relax)

    # cruise buttons. Not gated on calibration, so ACC still comes on at start.
    if CS.button_counter != self.last_button_counter:
      self.last_button_counter = CS.button_counter
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      if self._lkas_disabled and (CS.out.cruiseState.available or CS.out.cruiseState.enabled):
        self._acc_burst = 0
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, cancel=True))

      elif CC.cruiseControl.cancel:
        self._acc_burst = 0
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, cancel=True))

      elif (not self._lkas_disabled and CC.cruiseControl.resume
            and (CS.out.standstill or getattr(CS, "brake_hold", False) or getattr(CS, "_hold_release", False))):
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, resume=True))

      elif self.auto_enable_acc and not self._lkas_disabled and self.frame < self._acc_on_until and not CS.out.cruiseState.available:
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.button_counter + 1, das_bus, acc_on=True))
      elif CS.out.cruiseState.available:
        self.auto_enable_acc = False
        try:
          user_busy = self._prev_up or self._prev_down or bool(getattr(CS, "acc_resume", False))
          burst = getattr(self, "_acc_burst", 0)
          if burst > 0:
            self._acc_burst = burst - 1
            can_sends.append(chryslercan.create_cruise_buttons(
              self.packer, CS.button_counter + 1, das_bus,
              decel=self._acc_burst_down, accel=not self._acc_burst_down))
          elif (not user_busy and CC.enabled
                and CS.out.cruiseState.enabled and CS.out.vEgo > JVE_ACC_MIN_SPEED):
            car_set = float(CS.out.cruiseState.speed)
            comma_set = float(CC.hudControl.setSpeed)
            min_car_set = CS.out.vEgo - JVE_ACC_MAX_DROP
            # Never exceed comma's set speed (ignore unset/zero sentinel values).
            if 0.0 < comma_set < 65.0:
              if not self._is_metric:
                comma_set = round(comma_set * CV.MS_TO_MPH) * CV.MPH_TO_MS
              ceiling = comma_set
            else:
              ceiling = None
            # Cap how far the set speed may climb above current speed: driving
            # personality first, eco level tightens it further.
            personality_cap = JVE_ACC_PERSONALITY_CAP.get(self._personality)
            new_ceiling = eco_cap(CS.out.vEgo, self._eco_level, self._eco_speed_ahead,
                                  CS.out.vEgo + personality_cap if personality_cap is not None else None)
            if new_ceiling is not None:
              ceiling = new_ceiling if ceiling is None else min(ceiling, new_ceiling)
            target = self._model_target_speed()
            # Slow in curves: cap the target by what the curvature allows.
            if self._slow_curves:
              v_limit = curve_limit_speed(CS.out.vEgo, self._curv, self._slow_ratio, self._slow_dropoff)
              if v_limit is not None:
                ceiling = v_limit if ceiling is None else min(ceiling, v_limit)
            if target is not None:
              target = max(target, min_car_set)
            elif ceiling is not None:
              self.last_target = ceiling
            if ceiling is not None:
              target = ceiling if target is None else min(target, ceiling)
            down = None
            if target is not None:
              if target < car_set - JVE_SPEED_TOL:
                down = True
              elif target > car_set + JVE_SPEED_TOL:
                down = False
            elapsed = (self.frame - self._acc_tap_frame) * DT_CTRL
            fast_decel = down is True and target is not None and (car_set - target) > JVE_ACC_FAST_DECEL_ERR
            max_accel = self._eco_max_accel[self._eco_level - 1] if 0 < self._eco_level <= len(self._eco_max_accel) else 0.0
            tap_gap = JVE_ACC_FAST_DECEL_GAP if fast_decel else JVE_ACC_TAP_GAP * tap_gap_multiplier(max_accel)
            if down is not None and elapsed >= tap_gap:
              # Six 50 Hz frames (~120 ms) is a 1 mph tap. A longer hold is the stock 5 mph step.
              self._acc_burst = 5
              self._acc_burst_down = down
              self._acc_tap_frame = self.frame
              can_sends.append(chryslercan.create_cruise_buttons(
                self.packer, CS.button_counter + 1, das_bus, decel=down, accel=not down))
          else:
            self.last_target = float(CS.out.cruiseState.speed)
            self._target_smooth = None
        except Exception:
          pass

    # Auto follow: nudge the dash gap bars toward the speed-based target, like
    # the old beta. A tap or hold on the distance buttons takes over by hand.
    if self._auto_follow and CC.enabled and CS.out.cruiseState.enabled \
        and not CS.out.brakePressed \
        and not (getattr(CS, "acc_dist_inc", False) or getattr(CS, "acc_dist_dec", False)):
      bars = getattr(CS, "acc_bars", None)
      if bars is not None:
        target = follow_bar_target(CS.out.vEgo, *self._af_speeds)
        if bars != target and (self.frame - self._af_last_press) >= JVE_AF_PRESS_GAP_FRAMES:
          self._af_last_press = self.frame
          af_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0
          can_sends.append(chryslercan.create_cruise_buttons(
            self.packer, CS.button_counter + 1, af_bus,
            dist_inc=target > bars, dist_dec=target < bars))

    # HUD alerts. Green only while the bit is really commanding.
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        lat_available = lat and CS.out.gearShifter in _DRIVE_GEARS
        cruise_available = bool(CS.out.cruiseState.available)
        can_sends.append(chryslercan.create_lkas_hud(
          self.packer, self.CP, lat and self.lkas_control_bit_prev, CC.hudControl.visualAlert,
          self.hud_count, CS.lkas_car_model, CS.auto_high_beam,
          lat_available, cruise_available))
        self.hud_count += 1

    if self.frame % 10 == 0 and self.CP.carFingerprint not in RAM_CARS:
      try:
        heart = chryslercan.create_lkas_heartbit(self.packer, self._lkas_disabled, getattr(CS, "lkas_heartbit", None))
        if heart is not None:
          can_sends.append(heart)
      except Exception:
        pass

    # steering. Same shape as the beta: bit follows lat, torque only with the bit,
    # White Panda control bit on every frame, active bit only while steering.
    if self.CP.carFingerprint in _JEEP_RAMP and CS.out.vEgo < JVE_CITY_SPEED:
      self.params.STEER_STEP = 1
      self.params.STEER_DELTA_UP = 6
      self.params.STEER_DELTA_DOWN = 6
    else:
      self.params.STEER_STEP = self._steer_step
      self.params.STEER_DELTA_UP = self._steer_up
      self.params.STEER_DELTA_DOWN = self._steer_down
    if self.frame % self.params.STEER_STEP == 0:
      lkas_control_bit = lat
      # Turn the bit off when not in drive so park and reverse do not fault.
      if CS.out.gearShifter not in _DRIVE_GEARS:
        lkas_control_bit = False
      if lkas_control_bit and not self.lkas_control_bit_prev:
        # Pacifica EPS faults if the bit turns on while the driver is turning.
        # Hold it off until the wheel is still.
        if abs(CS.out.steeringTorqueEps) > 100:
          lkas_control_bit = False
        if self.next_lkas_control_change == 0:
          self.next_lkas_control_change = self.frame + JVE_BIT_DELAY
      else:
        if not lkas_control_bit:
          self.next_lkas_control_change = 0
      if lkas_control_bit and self.frame < self.next_lkas_control_change:
        lkas_control_bit = False
      apply_torque = 0
      if lat and lkas_control_bit:
        new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
        apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      self.apply_torque_last = apply_torque
      # Older EPS (no higher min speed flag) faults if the bit ever turns off.
      # Newer EPS is fine with it off. Only latch it for the older ones.
      if self._older_eps and not lkas_control_bit and self.lkas_control_bit_prev:
        lkas_control_bit = True
      self.lkas_control_bit_prev = lkas_control_bit

      lkas_msg = chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit)
      # White Panda bits only when one is connected. A Pacifica faults without it.
      if self._has_white_panda():
        can_sends.append(chryslercan.apply_white_panda_bits(lkas_msg, wp_active))
      else:
        can_sends.append(lkas_msg)

    # Brake hold is off unless the Developer switch is on. A failure here
    # must not change the steering command above.
    try:
      self._brake_hold(CC, CS, can_sends)
    except Exception:
      pass

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last

    return new_actuators, can_sends

  def _relax_wheel(self, CS):
    """Wheel stays light in park, reverse, neutral, and a slow parking turn."""
    gear = CS.out.gearShifter
    if gear in (GearShifter.park, GearShifter.reverse, GearShifter.neutral):
      return True
    if bool(CS.out.standstill):
      return True
    angle = abs(CS.out.steeringAngleDeg)
    if angle > JVE_HARD_ANGLE:
      return True
    if CS.out.vEgo < JVE_CRAWL_SPEED:
      return True
    if CS.out.vEgo < JVE_PARK_SPEED and angle > JVE_PARK_ANGLE:
      return True
    return False

  def _brake_hold_enabled(self):
    if self.CP.carFingerprint not in _BRAKE_HOLD_CARS:
      return False
    if self._brake_hold_on is None or self.frame % 50 == 0:
      self._brake_hold_on = self._params.get_bool("BrakeHold")
    return self._brake_hold_on

  def _brake_hold(self, CC, CS, can_sends):
    """Beta hold. Car state latches it and keeps cruise shown as on. This only
    sends the Jeep's own brake value after the Jeep has let go."""
    if not self._brake_hold_enabled():
      CS.brake_hold = False
      return
    das = CS.das_3
    if not das or "COUNTER" not in das:
      return
    changed = das["COUNTER"] != self.last_das_3_counter
    self.last_das_3_counter = das["COUNTER"]

    stopped = CS.out.vEgo < 0.5 or bool(CS.out.cruiseState.standstill)
    if (not CS.brake_hold and CS.cruise_active_actual and CS.forward_gear
        and not CS.out.gasPressed and not CS.out.brakePressed and stopped):
      CS.brake_hold = True

    if CS.brake_hold and (
      CS.out.vEgo > 1.0
      or CC.cruiseControl.cancel or bool(getattr(CS, "acc_cancel", False))
      or CS.out.gasPressed or CS.out.brakePressed or not CS.forward_gear
    ):
      CS.brake_hold = False
      CS._hold_release = False
      return

    # The planner sets resume when the lead pulls away. Hold the brakes until
    # that has been true briefly, then let go and press the Jeep's resume.
    if CS.brake_hold and CC.cruiseControl.resume and not CS.cruise_active_actual:
      self._resume_frames = getattr(self, "_resume_frames", 0) + 1
    elif not getattr(CS, "_hold_release", False):
      self._resume_frames = 0

    if getattr(CS, "_hold_release", False):
      if CS.cruise_active_actual or CS.out.gasPressed or CS.out.brakePressed or CS.out.vEgo > 1.0:
        CS._hold_release = False
        CS.brake_hold = False
        CS._stop_seen = False
      return

    if getattr(self, "_resume_frames", 0) >= 20 and CS.brake_hold and not CS.cruise_active_actual:
      CS._hold_release = True
      CS.brake_hold = False
      CS._stop_seen = False
      return

    if not CS.brake_hold:
      return
    if CS.cruise_active_actual:
      self.brake_hold_decel = min(self.brake_hold_decel, das.get("ACC_DECEL", 0.0)) if CS.out.standstill else -2.0
    else:
      can_sends.append(chryslercan.das_3_command(
        self.packer, 2 if changed else 3, False, False, None, 2, False,
        self.brake_hold_decel, False, das))
