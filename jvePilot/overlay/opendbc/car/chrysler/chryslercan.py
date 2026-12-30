from opendbc.car import structs
from opendbc.car.crc import CRC8J1850
from opendbc.car.chrysler.values import CUSW_CARS, RAM_CARS

VisualAlert = structs.CarControl.HUDControl.VisualAlert

# White Panda bits on LKAS_COMMAND byte 0. Stock 1.0 DBC has no names for these,
# so they are stamped after packing. Matches the beta DBC:
# WP_CONTROL bit 7, WP_ACTIVE bit 6. Torque starts at bit 2, control bit is bit 4.
WP_CONTROL_MASK = 0x80
WP_ACTIVE_MASK = 0x40


def create_lkas_hud(packer, CP, lkas_active, hud_alert, hud_count, car_model, auto_high_beam,
                    lat_available=False, cruise_available=False):
  # LKAS_HUD - Controls what lane-keeping icon is displayed
  #
  # == Color ==
  # 0 hidden?
  # 1 white
  # 2 green
  # 3 ldw / jvePilot "relaxed" (lat available, not commanding)
  #
  # Beta cluster mapping used by jvePilot: commanding stays 2, relaxed-but-ready
  # is 3, cruise-only is 1. That is the orange/green handoff on this Jeep.

  # == Lines ==
  # 03 white Lines
  # 04 grey lines
  # 09 left lane close
  # 0A right lane close
  # 0B left Lane very close
  # 0C right Lane very close
  # 0D left lane cross
  # 0E right lane cross

  # == Alerts ==
  # 7 Normal
  # 6 lane departure place hands on wheel
  #
  # Alert 6 is exactly "Lane Departure Detected / Place Hands on Steering Wheel".
  # Do not forward openpilot ldw or steerRequired here. A brake press disengages
  # openpilot, LDW fires, and this Jeep turns the LKAS icon white.
  _ = (hud_alert, lat_available, VisualAlert)

  color = 2 if lkas_active else 1
  lines = 3 if lkas_active else 0
  alerts = 7 if lkas_active else 0

  if hud_count < (1 * 4):  # first 3 seconds, 4Hz
    alerts = 1

  if not lkas_active:
    # Color 3 is a lane-departure warning on this Jeep. White means off.
    color = 1 if cruise_available else 0
    lines = 0
    alerts = 0

  values = {
    "LKAS_ICON_COLOR": color,
    "CAR_MODEL": car_model,
    "LKAS_LANE_LINES": lines,
    "LKAS_ALERTS": alerts if CP.carFingerprint not in CUSW_CARS else 0,
  }

  if CP.carFingerprint in RAM_CARS:
    values['AUTO_HIGH_BEAM_ON'] = auto_high_beam

  return packer.make_can_msg("DAS_6", 0, values)


def create_lkas_command(packer, CP, apply_torque, lkas_control_bit):
  enabled_val = 2 if CP.carFingerprint in RAM_CARS else 1
  values = {
    "STEERING_TORQUE": apply_torque,
    "LKAS_CONTROL_BIT": enabled_val if lkas_control_bit else 0,
  }
  return packer.make_can_msg("LKAS_COMMAND", 0, values)


def apply_white_panda_bits(msg, lat_active):
  """Beta always set WP_CONTROL. WP_ACTIVE follows lateral, which is what tells the White Panda to let the EPS accept torque under 39 mph."""
  addr, dat, bus = msg
  if not dat:
    return msg
  raw = bytearray(dat)
  raw[0] |= WP_CONTROL_MASK
  if lat_active:
    raw[0] |= WP_ACTIVE_MASK
  raw[-1] = chrysler_checksum(addr, None, raw) & 0xFF
  return addr, bytes(raw), bus


def create_lkas_heartbit(packer, lkas_disabled, heartbit):
  """Replace the camera heartbeat. One bit follows the dash LKAS switch."""
  if not heartbit or "LKAS_DISABLED" not in heartbit:
    return None
  values = dict(heartbit)
  values["LKAS_DISABLED"] = 1 if lkas_disabled else 0
  return packer.make_can_msg("LKAS_HEARTBIT", 0, values)


def create_cruise_buttons(packer, frame, bus, cancel=False, resume=False, acc_on=False, accel=False, decel=False,
                          dist_inc=False, dist_dec=False):
  values = {
    "ACC_Cancel": cancel,
    "ACC_Resume": resume,
    "ACC_OnOff": acc_on,
    "ACC_Accel": accel,
    "ACC_Decel": decel,
    "ACC_Distance_Inc": dist_inc,
    "ACC_Distance_Dec": dist_dec,
    "COUNTER": frame % 0x10,
  }
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)


def das_3_command(packer, counter_offset, go, torque_req, torque, max_gear, stop, brake, brake_prep, das_3):
  """Same DAS_3 hold message the beta sent in chill mode."""
  values = dict(das_3)
  values['ACC_AVAILABLE'] = 1
  values['ACC_ACTIVE'] = 1
  values['COUNTER'] = (das_3['COUNTER'] + counter_offset) % 0x10
  if go is not None:
    values['ACC_GO'] = go
  if stop is not None:
    values['ACC_STANDSTILL'] = stop
  if brake is not None:
    values['ACC_DECEL_REQ'] = 1
    values['ACC_DECEL'] = brake
    values['ACC_BRK_PREP'] = brake_prep
  if torque is not None:
    values['ENGINE_TORQUE_REQUEST_MAX'] = torque_req
    values['ENGINE_TORQUE_REQUEST'] = torque
  if max_gear is not None:
    values['GR_MAX_REQ'] = max_gear
  return packer.make_can_msg("DAS_3", 0, values)


def chrysler_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0xFF
  for i in range(len(d) - 1):
    crc ^= d[i]
    crc = CRC8J1850[crc]
  return crc ^ 0xFF


def fca_giorgio_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(len(d) - 1):
    crc ^= d[i]
    crc = CRC8J1850[crc]
  if address == 0xDE:
    return crc ^ 0x10
  elif address == 0x106:
    return crc ^ 0xF6
  elif address == 0x122:
    return crc ^ 0xF1
  else:
    return crc ^ 0x0A
