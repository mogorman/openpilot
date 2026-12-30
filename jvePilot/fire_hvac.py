#!/usr/bin/env python3
"""Probe the Chrysler HVAC blower frame over CAN.

The 0x3CE frame carries the blower level in byte 0 when captured from the
bus, and it tracks the panel buttons. Whether replaying it commands the
blower or only mirrors its state is the open question this answers.
Run on the comma three, car parked:

    python3 -m jvePilot.fire_hvac 0|1|2|3|4|5

If the blower obeys, 0x3CE is a command frame and the rest of the HVAC
protocol is reachable. If nothing changes, it is status-only feedback.
"""
import os
import sys

# make `openpilot.cereal` importable whether invoked by path or as -m
_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _ROOT not in sys.path:
  sys.path.insert(0, _ROOT)

from openpilot.common.params import Params


def main():
  if len(sys.argv) != 2 or not sys.argv[1].isdigit() or not 0 <= int(sys.argv[1]) <= 5:
    print("usage: python3 -m jvePilot.fire_hvac <0-5>")
    raise SystemExit(1)
  lvl = int(sys.argv[1])
  Params().put("JveLockCommand", f"fan{lvl}")
  print(f"sent fan level {lvl} (needs the car stopped; the burst fires within ~0.2 s).")


if __name__ == "__main__":
  main()