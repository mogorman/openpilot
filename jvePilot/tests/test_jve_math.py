import math

from jvePilot.jve_math import CV_MPH_TO_MS, curve_limit_speed, eco_cap, follow_bar_target, tap_gap_multiplier


def test_follow_bar_target():
  assert follow_bar_target(5.0, 6.7, 13.4, 29.1) == 0
  assert follow_bar_target(6.7, 6.7, 13.4, 29.1) == 1      # exactly at threshold: above
  assert follow_bar_target(10.0, 6.7, 13.4, 29.1) == 1
  assert follow_bar_target(20.0, 6.7, 13.4, 29.1) == 2
  assert follow_bar_target(50.0, 6.7, 13.4, 29.1) == 3
  assert follow_bar_target(0.0, 6.7, 13.4, 29.1) == 0


def test_eco_cap():
  # level 0: personality cap only
  assert eco_cap(20.0, 0, [7.0, 5.0], personality_cap=8.0) == 8.0
  # level 0, no personality: nothing
  assert eco_cap(20.0, 0, [7.0, 5.0]) is None
  # eco 1 tighter than a loose personality cap
  cap = eco_cap(20.0, 1, [7.0, 5.0], personality_cap=25.0)
  assert abs(cap - (20.0 + 7.0 * CV_MPH_TO_MS)) < 1e-9
  # eco 2 looser than personality: personality wins
  assert eco_cap(20.0, 2, [7.0, 5.0], personality_cap=21.0) == 21.0
  # out of range level ignored
  assert eco_cap(20.0, 5, [7.0, 5.0], personality_cap=3.0) == 3.0


def test_tap_gap_multiplier():
  assert tap_gap_multiplier(0) == 1.0
  assert tap_gap_multiplier(-1) == 1.0
  assert tap_gap_multiplier(2.0) == 1.0          # standard: no change
  assert abs(tap_gap_multiplier(1.0) - 2.0) < 1e-9
  assert abs(tap_gap_multiplier(1.5) - 4.0 / 3.0) < 1e-9
  assert tap_gap_multiplier(0.1) == 4.0          # clamped
  assert tap_gap_multiplier(100.0) == 1.0        # clamped


def test_curve_limit_speed():
  # straight road: skipped
  assert curve_limit_speed(20.0, 0.0, 1.0, 2.0) is None
  assert curve_limit_speed(20.0, float("nan"), 1.0, 2.0) is None
  # above ~79 m/s the a_y budget goes negative, skipped
  assert curve_limit_speed(90.0, 0.01, 1.0, 2.0) is None
  # gentle curve, defaults behave like the old beta (dropOff 2 = identity)
  v = curve_limit_speed(20.0, 0.01, 1.0, 2.0)
  assert v is not None and abs(v - math.sqrt((2.975 - 20.0 * 0.0375) / 0.01)) < 1e-9
  # tighter curve -> slower
  assert curve_limit_speed(20.0, 0.05, 1.0, 2.0) < v
  # ratio scales linearly
  assert abs(curve_limit_speed(20.0, 0.01, 0.8, 2.0) - 0.8 * v) < 1e-9
  # dropOff changes the exponent
  assert curve_limit_speed(20.0, 0.01, 1.0, 3.0) != v


if __name__ == "__main__":
  test_follow_bar_target()
  test_eco_cap()
  test_tap_gap_multiplier()
  test_curve_limit_speed()
  print("all jve_math tests passed")