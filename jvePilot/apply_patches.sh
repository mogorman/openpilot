#!/usr/bin/env bash
# Copy the jvePilot Chrysler files into the opendbc checkout on every boot.
cd "$(dirname "$0")/.." || exit 0

OVER=jvePilot/overlay/opendbc/car/chrysler
DEST=opendbc_repo/opendbc/car/chrysler
if [ -d "$OVER" ] && [ -d "$DEST" ]; then
  cp -f "$OVER/carcontroller.py" "$DEST/carcontroller.py"
  cp -f "$OVER/chryslercan.py" "$DEST/chryslercan.py"
  cp -f "$OVER/carcontroller_acc.py" "$DEST/carcontroller_acc.py"
  cp -f "$OVER/carstate_acc.py" "$DEST/carstate_acc.py"
  cp -f "$OVER/interface.py" "$DEST/interface.py"
fi

# Car state is copied every boot, then the parking-lot steer relax is applied.
# The brake hold is inside this file. A text patch was not reaching the
# car state openpilot publishes, so cruise still canceled.
CS=$DEST/carstate.py
if [ -f "$OVER/carstate.py" ]; then
  cp -f "$OVER/carstate.py" "$CS"
fi

# Parking relax, under 4 mph with the wheel turned. Once only.
if [ -f "$CS" ] && ! grep -q "low_speed_and_turning" "$CS" 2>/dev/null; then
  sed -i '/self.lkas_car_model = -1/a \    self.above_steer_angle_alert = False' "$CS" 2>/dev/null || true
  sed -i 's/ret.steerFaultTemporary = cp.vl\["EPS_2"\]\["LKAS_TEMPORARY_FAULT"\] == 1/      # jvePilot parking relax\n      if abs(ret.steeringAngleDeg) > 200:\n        self.above_steer_angle_alert = True\n      elif abs(ret.steeringAngleDeg) < 180:\n        self.above_steer_angle_alert = False\n      try:\n        backward = cp.vl["ESP_6"]["MOVING_FORWARD"] == 0 and ret.vEgoRaw > 0\n      except Exception:\n        backward = False\n      low_speed_and_turning = ret.vEgoRaw < 1.788 and abs(ret.steeringAngleDeg) > 45\n      ret.steerFaultTemporary = (\n        cp.vl["EPS_2"]["LKAS_TEMPORARY_FAULT"] == 1 or\n        cp.vl["EPS_2"]["LKAS_STATE"] == 12 or\n        self.above_steer_angle_alert or\n        backward or\n        low_speed_and_turning\n      )/' "$CS" 2>/dev/null || true
fi

# Set + / set - button state, so a tap can step 5 mph. Once only.
if [ -f "$CS" ] && ! grep -q "jve set speed buttons" "$CS" 2>/dev/null; then
  python3 - "$CS" << 'PY'
import sys
p = sys.argv[1]
t = open(p).read()
old = '    self.button_counter = cp.vl["CRUISE_BUTTONS"]["COUNTER"]\n'
new = old + '''    # jve set speed buttons
    try:
      self.acc_set_up = cp.vl["CRUISE_BUTTONS"]["ACC_Accel"] == 1
      self.acc_set_down = cp.vl["CRUISE_BUTTONS"]["ACC_Decel"] == 1
    except Exception:
      self.acc_set_up = False
      self.acc_set_down = False
'''
if old not in t:
    sys.exit(0)
open(p, "w").write(t.replace(old, new, 1))
PY
fi

# If an earlier boot added the bare button reads, wrap them so a Ram
# without those signals cannot take the car down.
if [ -f "$CS" ] && grep -q 'self.acc_set_up = cp.vl\["CRUISE_BUTTONS"\]\["ACC_Accel"\] == 1' "$CS" 2>/dev/null; then
  python3 - "$CS" << 'PY'
import sys
p = sys.argv[1]
t = open(p).read()
old = '''    # jve set speed buttons
    self.acc_set_up = cp.vl["CRUISE_BUTTONS"]["ACC_Accel"] == 1
    self.acc_set_down = cp.vl["CRUISE_BUTTONS"]["ACC_Decel"] == 1
'''
new = '''    # jve set speed buttons
    try:
      self.acc_set_up = cp.vl["CRUISE_BUTTONS"]["ACC_Accel"] == 1
      self.acc_set_down = cp.vl["CRUISE_BUTTONS"]["ACC_Decel"] == 1
    except Exception:
      self.acc_set_up = False
      self.acc_set_down = False
'''
if old not in t:
    sys.exit(0)
open(p, "w").write(t.replace(old, new, 1))
PY
fi

# Panda safety. SConstruct copies these before the firmware build. This copy
# keeps a later manual scons in sync with the same files.
SAFE_OVER=jvePilot/overlay/opendbc/safety
SAFE_DEST=opendbc_repo/opendbc/safety
if [ -d "$SAFE_OVER" ] && [ -d "$SAFE_DEST" ]; then
  cp -f "$SAFE_OVER/safety.h" "$SAFE_DEST/safety.h"
  cp -f "$SAFE_OVER/modes/chrysler.h" "$SAFE_DEST/modes/chrysler.h"
  cp -f "$SAFE_OVER/modes/chrysler_cusw.h" "$SAFE_DEST/modes/chrysler_cusw.h"
fi
