# Long off: the 1.0 stock ACC path, unchanged from before long was merged.
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.chrysler.values import CUSW_CARS, DBC, STEER_THRESHOLD, RAM_CARS, ChryslerFlags
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase

ButtonType = structs.CarState.ButtonEvent.Type


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.CP = CP
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.auto_high_beam = 0
    self.button_counter = 0
    self.lkas_car_model = -1
    self.above_steer_angle_alert = False

    if CP.carFingerprint in RAM_CARS:
      self.shifter_values = can_define.dv["Transmission_Status"]["Gear_State"]
    else:
      self.shifter_values = can_define.dv["GEAR"]["PRNDL"]

    self.distance_button = 0
    self.acc_set_up = False
    self.acc_set_down = False
    self.acc_resume = False
    self.acc_cancel = False
    self.acc_dist_inc = False
    self.acc_dist_dec = False
    self.acc_bars = None
    self.lkas_button = False
    self.lkas_heartbit = None
    self.brake_hold = False
    self.das_3 = {}
    self.acc_accelerating = False
    self.acc_decelerating = False
    self.cruise_active_actual = False
    self.forward_gear = False
    self.acc_on_button_prev = False
    self.acc_on_latched = False
    self._brake_hold_on = False
    self._bh_params = None
    self._bh_frame = 0
    self._stop_seen = False

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.carFingerprint in CUSW_CARS:
      return self.update_cusw(cp, cp_cam)

    ret = structs.CarState()

    prev_distance_button = self.distance_button
    prev_acc_set_up = self.acc_set_up
    prev_acc_set_down = self.acc_set_down
    prev_acc_resume = self.acc_resume
    prev_acc_cancel = self.acc_cancel
    self.distance_button = cp.vl["CRUISE_BUTTONS"]["ACC_Distance_Dec"]

    # lock info
    ret.doorOpen = any([cp.vl["BCM_1"]["DOOR_OPEN_FL"],
                        cp.vl["BCM_1"]["DOOR_OPEN_FR"],
                        cp.vl["BCM_1"]["DOOR_OPEN_RL"],
                        cp.vl["BCM_1"]["DOOR_OPEN_RR"]])
    ret.seatbeltUnlatched = cp.vl["ORC_1"]["SEATBELT_DRIVER_UNLATCHED"] == 1

    # brake pedal
    ret.brakePressed = cp.vl["ESP_1"]['Brake_Pedal_State'] == 1  # Physical brake pedal switch

    # gas pedal
    ret.gasPressed = cp.vl["ECM_5"]["Accelerator_Position"] > 1e-5

    # car speed
    ret.vEgoRaw = cp.vl["ESP_8"]["Vehicle_Speed"] * CV.KPH_TO_MS
    if self.CP.carFingerprint in RAM_CARS:
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(cp.vl["Transmission_Status"]["Gear_State"], None))
    else:
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(cp.vl["GEAR"]["PRNDL"], None))
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = not ret.vEgoRaw > 0.001

    # button presses
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(200, cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 1,
                                                                       cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 2)
    ret.genericToggle = cp.vl["STEERING_LEVERS"]["HIGH_BEAM_PRESSED"] == 1

    # steering wheel
    ret.steeringAngleDeg = cp.vl["STEERING"]["STEERING_ANGLE"] + cp.vl["STEERING"]["STEERING_ANGLE_HP"]
    ret.steeringRateDeg = cp.vl["STEERING"]["STEERING_RATE"]
    ret.steeringTorque = cp.vl["EPS_2"]["COLUMN_TORQUE"]
    ret.steeringTorqueEps = cp.vl["EPS_2"]["EPS_TORQUE_MOTOR"]
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD

    # cruise state
    cp_cruise = cp_cam if self.CP.carFingerprint in RAM_CARS else cp

    ret.cruiseState.enabled = cp_cruise.vl["DAS_3"]["ACC_ACTIVE"] == 1
    try:
      acc_on_pressed = cp.vl["CRUISE_BUTTONS"]["ACC_OnOff"] == 1
    except Exception:
      acc_on_pressed = False
    if acc_on_pressed and not self.acc_on_button_prev:
      self.acc_on_latched = not self.acc_on_latched
    self.acc_on_button_prev = acc_on_pressed
    if ret.cruiseState.enabled:
      self.acc_on_latched = True
    ret.cruiseState.available = cp_cruise.vl["DAS_3"]["ACC_AVAILABLE"] == 1 or self.acc_on_latched
    ret.cruiseState.speed = cp_cruise.vl["DAS_4"]["ACC_SET_SPEED_KPH"] * CV.KPH_TO_MS
    ret.cruiseState.nonAdaptive = cp_cruise.vl["DAS_4"]["ACC_STATE"] in (1, 2)  # 1 NormalCCOn and 2 NormalCCSet
    ret.cruiseState.standstill = cp_cruise.vl["DAS_3"]["ACC_STANDSTILL"] == 1
    # jve brake hold. Same idea as feature/brake-hold. Steering does not use this.
    # This Jeep still shows about 0.1 mph when it is stopped, so the stock
    # standstill bit never turns on. Treat that as stopped.
    self.das_3 = dict(cp_cruise.vl["DAS_3"])
    self.acc_accelerating = self.das_3.get("ENGINE_TORQUE_REQUEST_MAX", 0) == 1
    self.acc_decelerating = self.das_3.get("ACC_DECEL_REQ", 0) == 1
    self.cruise_active_actual = self.das_3.get("ACC_ACTIVE", 0) == 1
    _stopped_gears = []
    for _name in ("park", "reverse", "neutral", "unknown"):
      if hasattr(structs.CarState.GearShifter, _name):
        _stopped_gears.append(getattr(structs.CarState.GearShifter, _name))
    self.forward_gear = ret.gearShifter not in tuple(_stopped_gears)
    wheels_stopped = ret.vEgo < 0.5 or ret.cruiseState.standstill
    self._bh_frame = getattr(self, "_bh_frame", 0) + 1
    if getattr(self, "_bh_params", None) is None or self._bh_frame % 50 == 0:
      try:
        from openpilot.common.params import Params
        from opendbc.car.chrysler.values import CAR
        if getattr(self, "_bh_params", None) is None:
          self._bh_params = Params()
        self._brake_hold_on = bool(self._bh_params.get_bool("BrakeHold")) and self.CP.carFingerprint in (
          CAR.JEEP_GRAND_CHEROKEE, CAR.JEEP_GRAND_CHEROKEE_2019,
          CAR.CHRYSLER_PACIFICA_2018, CAR.CHRYSLER_PACIFICA_2018_HYBRID,
          CAR.CHRYSLER_PACIFICA_2019_HYBRID, CAR.CHRYSLER_PACIFICA_2020)
      except Exception:
        self._brake_hold_on = False
    if getattr(self, "_hold_release", False):
      if self.cruise_active_actual or ret.gasPressed or ret.brakePressed or not self.forward_gear or ret.vEgo > 1.0:
        self._hold_release = False
        self._stop_seen = False
        self.brake_hold = False
      else:
        # Lead is leaving. Stay shown as on so it does not flash white, but
        # do not command the brake. The controller is pressing resume.
        self.brake_hold = False
        ret.cruiseState.enabled = True
        ret.cruiseState.available = True
        ret.cruiseState.standstill = True
        if ret.vEgo < 0.01:
          ret.vEgo = 0.01
          ret.vEgoRaw = 0.01
        ret.standstill = False
    elif self._brake_hold_on and self.cruise_active_actual and self.forward_gear and wheels_stopped and not ret.gasPressed and not ret.brakePressed:
      self._stop_seen = True
    if not getattr(self, "_hold_release", False):
      if ret.gasPressed or ret.brakePressed or not self.forward_gear or ret.vEgo > 1.0:
        self._stop_seen = False
        self.brake_hold = False
      elif self._brake_hold_on and self._stop_seen and wheels_stopped:
        self.brake_hold = True
      if self.brake_hold and self.forward_gear and ret.vEgo < 1.0:
        ret.cruiseState.enabled = True
        ret.cruiseState.available = True
        ret.cruiseState.standstill = True
        # 0.01 m/s is just above the 0.001 cutoff, so this is not a dead stop.
        if ret.vEgo < 0.01:
          ret.vEgo = 0.01
          ret.vEgoRaw = 0.01
        ret.standstill = False
    try:
      self.acc_cancel = cp.vl["CRUISE_BUTTONS"]["ACC_Cancel"] == 1
    except Exception:
      self.acc_cancel = False
    ret.accFaulted = cp_cruise.vl["DAS_3"]["ACC_FAULTED"] != 0

    if self.CP.carFingerprint in RAM_CARS:
      # Auto High Beam isn't Located in this message on chrysler or jeep currently located in 729 message
      self.auto_high_beam = cp_cam.vl["DAS_6"]['AUTO_HIGH_BEAM_ON']
      ret.steerFaultTemporary = cp.vl["EPS_3"]["DASM_FAULT"] == 1
    else:
      if abs(ret.steeringAngleDeg) > 200:
        self.above_steer_angle_alert = True
      elif abs(ret.steeringAngleDeg) < 180:
        self.above_steer_angle_alert = False
      try:
        backward = cp.vl["ESP_6"]["MOVING_FORWARD"] == 0 and ret.vEgoRaw > 0
      except Exception:
        backward = False
      low_speed_and_turning = ret.vEgoRaw < 1.788 and abs(ret.steeringAngleDeg) > 45
      ret.steerFaultTemporary = (
        cp.vl["EPS_2"]["LKAS_TEMPORARY_FAULT"] == 1 or
        cp.vl["EPS_2"]["LKAS_STATE"] == 12 or
        self.above_steer_angle_alert or
        backward or
        low_speed_and_turning
      )
      ret.steerFaultPermanent = cp.vl["EPS_2"]["LKAS_STATE"] == 4

    # blindspot sensors
    if self.CP.flags & ChryslerFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["BSM_1"]["LEFT_STATUS"] == 1
      ret.rightBlindspot = cp.vl["BSM_1"]["RIGHT_STATUS"] == 1

    self.lkas_car_model = cp_cam.vl["DAS_6"]["CAR_MODEL"]
    self.button_counter = cp.vl["CRUISE_BUTTONS"]["COUNTER"]
    # jve set speed buttons
    try:
      self.acc_set_up = cp.vl["CRUISE_BUTTONS"]["ACC_Accel"] == 1
      self.acc_set_down = cp.vl["CRUISE_BUTTONS"]["ACC_Decel"] == 1
      self.acc_resume = cp.vl["CRUISE_BUTTONS"]["ACC_Resume"] == 1
    except Exception:
      self.acc_set_up = False
      self.acc_set_down = False
      self.acc_resume = False
    # jve auto follow distance buttons and the gap bars the dash currently shows
    try:
      self.acc_dist_inc = cp.vl["CRUISE_BUTTONS"]["ACC_Distance_Inc"] == 1
      self.acc_dist_dec = cp.vl["CRUISE_BUTTONS"]["ACC_Distance_Dec"] == 1
    except Exception:
      self.acc_dist_inc = False
      self.acc_dist_dec = False
    try:
      self.acc_bars = min(3, max(0, int(cp.vl["DAS_4"]["ACC_DISTANCE_CONFIG_2"])))
    except Exception:
      self.acc_bars = None
    # Dash LKAS button. The heartbeat is the camera's copy on bus 2.
    self.lkas_button = False
    self.lkas_heartbit = None
    if self.CP.carFingerprint not in RAM_CARS:
      try:
        self.lkas_button = cp.vl["TRACTION_BUTTON"]["TOGGLE_LKAS"] == 1
      except Exception:
        self.lkas_button = False
      try:
        heart = cp_cam.vl["LKAS_HEARTBIT"]
        if "LKAS_DISABLED" in heart:
          self.lkas_heartbit = dict(heart)
      except Exception:
        self.lkas_heartbit = None

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(int(self.acc_set_up), int(prev_acc_set_up), {1: ButtonType.accelCruise}),
      *create_button_events(int(self.acc_set_down), int(prev_acc_set_down), {1: ButtonType.decelCruise}),
      *create_button_events(int(self.acc_resume), int(prev_acc_resume), {1: ButtonType.resumeCruise}),
      *create_button_events(int(self.acc_cancel), int(prev_acc_cancel), {1: ButtonType.cancel}),
    ]

    return ret

  def update_cusw(self, cp, cp_cam):
    ret = structs.CarState()

    ret.doorOpen = any([cp.vl["DOORS"]["DOOR_OPEN_FL"],
                        cp.vl["DOORS"]["DOOR_OPEN_FR"],
                        cp.vl["DOORS"]["DOOR_OPEN_RL"],
                        cp.vl["DOORS"]["DOOR_OPEN_RR"]])
    ret.seatbeltUnlatched = bool(cp.vl["SEATBELT_STATUS"]["SEATBELT_DRIVER_UNLATCHED"])

    ret.brakePressed = bool(cp.vl["BRAKE_3"]["DRIVER_BRAKE_SWITCH"])
    ret.gasPressed = cp.vl["ACCEL_GAS"]["GAS_HUMAN"] > 0

    ret.espDisabled = bool(cp.vl["TRACTION_BUTTON"]["TRACTION_OFF"])

    ret.vEgoRaw = cp.vl["BRAKE_1"]["VEHICLE_SPEED"]
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = not ret.vEgoRaw > 0.001
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS_FRONT"]["WHEEL_SPEED_FL"],
      cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RR"],
      cp.vl["WHEEL_SPEEDS_REAR"]["WHEEL_SPEED_RL"],
      cp.vl["WHEEL_SPEEDS_FRONT"]["WHEEL_SPEED_FR"],
      unit=1,
    )

    ret.leftBlinker = cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 1
    ret.rightBlinker = cp.vl["STEERING_LEVERS"]["TURN_SIGNALS"] == 2
    ret.steeringAngleDeg = cp.vl["STEERING"]["STEER_ANGLE"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(cp.vl["GEAR"]["PRNDL"], None))

    ret.cruiseState.speed = cp.vl["ACC_HUD"]["ACC_SET_SPEED_KMH"] * CV.KPH_TO_MS
    ret.cruiseState.available = bool(cp.vl["ACC_CONTROL"]["ACC_MAIN_ON"])
    ret.cruiseState.enabled = bool(cp.vl["ACC_CONTROL"]["ACC_ACTIVE"])

    ret.steeringTorque = cp.vl["EPS_STATUS"]["TORQUE_DRIVER"]
    ret.steeringTorqueEps = cp.vl["EPS_STATUS"]["TORQUE_MOTOR"]
    ret.steeringPressed = abs(ret.steeringTorque) > STEER_THRESHOLD
    ret.steerFaultPermanent = bool(cp.vl["EPS_STATUS"]["LKAS_FAULT"])

    if self.CP.flags & ChryslerFlags.HAS_BSM:
      ret.leftBlindspot = bool(cp.vl["BSM_LEFT"]["LEFT_DETECTED"])
      ret.rightBlindspot = bool(cp.vl["BSM_RIGHT"]["RIGHT_DETECTED"])

    self.lkas_car_model = cp_cam.vl["DAS_6"]["CAR_MODEL"]

    return ret

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
