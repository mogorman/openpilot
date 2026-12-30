# Drop-in replacement snippet for opendbc/car/chrysler/carstate.py
# In the non-RAM else block, replace the stock steerFaultTemporary lines with:

# jvePilot parking / reverse relax
if abs(ret.steeringAngleDeg) > 200:
  self.above_steer_angle_alert = True
elif abs(ret.steeringAngleDeg) < 180:
  self.above_steer_angle_alert = False

try:
  backward = cp.vl["ESP_6"]["MOVING_FORWARD"] == 0 and ret.vEgoRaw > 0
except Exception:
  backward = False

# 4 mph (1.788 m/s) + turning more than 45 degrees
low_speed_and_turning = ret.vEgoRaw < 1.788 and abs(ret.steeringAngleDeg) > 45

ret.steerFaultTemporary = (
  cp.vl["EPS_2"]["LKAS_TEMPORARY_FAULT"] == 1 or
  cp.vl["EPS_2"]["LKAS_STATE"] == 12 or
  self.above_steer_angle_alert or
  backward or
  low_speed_and_turning
)
ret.steerFaultPermanent = cp.vl["EPS_2"]["LKAS_STATE"] == 4

# Also add in __init__:
# self.above_steer_angle_alert = False
