#!/usr/bin/env python3
from opendbc.car import get_safety_config, structs
from opendbc.car.chrysler.carcontroller import CarController
from opendbc.car.chrysler.carstate import CarState
from opendbc.car.chrysler.carcontroller_acc import CarController as AccCarController
from opendbc.car.chrysler.carstate_acc import CarState as AccCarState
from opendbc.car.chrysler.radar_interface import RadarInterface
from opendbc.car.chrysler.values import CAR, CUSW_CARS, RAM_HD, RAM_DT, RAM_CARS, ChryslerFlags, ChryslerSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase


def _jve_bool(key):
  try:
    from openpilot.common.params import Params
    return Params().get_bool(key)
  except Exception:
    return False


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.low,)

  def __init__(self, CP: structs.CarParams):
    # Long off runs the stock ACC path. Decided once here so state and controller always match.
    acc_mode = (not CP.pcmCruise) or (CP.carFingerprint in CUSW_CARS and not _jve_bool("AlphaLongitudinalEnabled"))
    if acc_mode:
      self.CarState = AccCarState
      self.CarController = AccCarController
    super().__init__(CP)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "chrysler"

    # TODO: Chrysler CUSW in dashcam pending comma safety validation and a fix for LKAS fault on disengage
    ret.dashcamOnly = candidate in (RAM_HD | CUSW_CARS)

    # radar parsing needs some work, see https://github.com/commaai/openpilot/issues/26842
    ret.radarUnavailable = True # Bus.radar not in DBC[candidate][Bus.radar]
    ret.steerActuatorDelay = 0.1
    ret.steerLimitTimer = 0.4

    # safety config
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.chrysler)]
    if candidate in RAM_HD:
      ret.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.RAM_HD.value
    elif candidate in RAM_DT:
      ret.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.RAM_DT.value
    elif candidate in CUSW_CARS:
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.chryslerCusw)]

    # Beta default for every Chrysler: torque kp 1.0, kf 1.0, ki 0.3.
    # Lat-accel factor and friction come from the same tables beta used.
    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
    if candidate not in RAM_CARS:
      # Newer FW versions standard on the following platforms, or flashed by a dealer onto older platforms have a higher minimum steering speed.
      new_eps_platform = candidate in (CAR.CHRYSLER_PACIFICA_2019_HYBRID, CAR.CHRYSLER_PACIFICA_2020, CAR.JEEP_GRAND_CHEROKEE_2019, CAR.DODGE_DURANGO)
      new_eps_firmware = any(fw.ecu == 'eps' and fw.fwVersion[:4] >= b"6841" for fw in car_fw)
      if new_eps_platform or new_eps_firmware:
        ret.flags |= ChryslerFlags.HIGHER_MIN_STEERING_SPEED.value

    # Chrysler. Beta stayed on torque unless jvePilot.settings.steer.pid was on.
    if candidate in (CAR.CHRYSLER_PACIFICA_2018, CAR.CHRYSLER_PACIFICA_2018_HYBRID, CAR.CHRYSLER_PACIFICA_2019_HYBRID,
                     CAR.CHRYSLER_PACIFICA_2020, CAR.DODGE_DURANGO):
      # Pacifica only: a little more delay + softer torque so bumps don't start a sustained wheel wobble.
      # Jeep is left alone (it's already perfect).
      ret.steerActuatorDelay = 0.15
      if _jve_bool("jvePilot.settings.steer.pid"):
        ret.lateralTuning.init('pid')
        ret.lateralTuning.pid.kpBP, ret.lateralTuning.pid.kiBP = [[9., 20.], [9., 20.]]
        ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.15, 0.30], [0.03, 0.05]]
        ret.lateralTuning.pid.kf = 0.00006
      else:
        # Soften the default torque a touch at low speed without changing the overall character.
        ret.lateralTuning.torque.kp = 0.85
        ret.lateralTuning.torque.ki = 0.25

    # Jeep
    elif candidate == CAR.JEEP_CHEROKEE_5TH_GEN:
      ret.steerActuatorDelay = 0.15

    elif candidate in (CAR.JEEP_GRAND_CHEROKEE, CAR.JEEP_GRAND_CHEROKEE_2019):
      # Always torque. The optional PID is what boats this Jeep when it is
      # offset from the path. Beta only used that PID if the toggle was on.
      ret.steerActuatorDelay = 0.2

    # Ram. Beta never put these on PID. Torque factors are the stock override
    # beta already shipped: 1500 lat-accel 2.0 friction 0.05, HD 1.4 / 0.05.
    elif candidate == CAR.RAM_1500_5TH_GEN:
      ret.steerActuatorDelay = 0.2
      ret.wheelbase = 3.88
      # Older EPS FW allow steer to zero
      if any(fw.ecu == 'eps' and b"68" < fw.fwVersion[:4] <= b"6831" for fw in car_fw):
        ret.minSteerSpeed = 0.

    elif candidate == CAR.RAM_HD_5TH_GEN:
      ret.steerActuatorDelay = 0.2

    else:
      raise ValueError(f"Unsupported car: {candidate}")

    if ret.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED:
      # TODO: allow these cars to steer down to 13 m/s if already engaged.
      # TODO: Durango 2020 may be able to steer to zero once above 38 kph
      ret.minSteerSpeed = 17.5  # m/s 17 on the way up, 13 on the way down once engaged.

    # White panda sends 0x4FF. Beta persisted the setting the first time it
    # saw one so low-speed steering stayed allowed across boots.
    if (0x4FF in fingerprint[0]) or _jve_bool("jvePilot.settings.steer.noMinimum"):
      try:
        from openpilot.common.params import Params
        Params().put_bool_nonblocking("jvePilot.settings.steer.noMinimum", True)
      except Exception:
        pass
      ret.minSteerSpeed = -0.1
    ret.centerToFront = ret.wheelbase * 0.44
    if (0x62cc033 if candidate in CUSW_CARS else 0x2d0) in fingerprint[0]:
      ret.flags |= ChryslerFlags.HAS_BSM.value

    # Comma long. Planner owns the speed.
    ret.alphaLongitudinalAvailable = True
    if _jve_bool("AlphaLongitudinalEnabled"):
      ret.openpilotLongitudinalControl = True
      ret.pcmCruise = True
    elif candidate not in CUSW_CARS:
      # Long off: separate comma's set speed from the car's PCM set speed so CarController
      # can adjust stock ACC to track the model's target speed.
      ret.openpilotLongitudinalControl = True
      ret.pcmCruise = False

    return ret
