"""Pure math helpers for the jvePilot Chrysler overlay. No imports on purpose
so they stay unit-testable without the car stack."""

import math

CV_MPH_TO_MS = 0.44704
# Standard-personality headroom the tap engine ramps toward, in m/s^2.
JVE_STANDARD_ACCEL = 2.0


def eco_cap(v_ego, eco_level, speed_ahead_levels, personality_cap=None):
  """Cap on how far the ACC set speed may climb above current speed, in m/s.

  eco_level 0 leaves the personality cap alone. Levels 1+ also clamp to
  speed_ahead_levels[eco_level-1] mph over current speed. Returns None when
  neither applies."""
  caps = []
  if personality_cap is not None:
    caps.append(personality_cap)
  if 0 < eco_level <= len(speed_ahead_levels):
    caps.append(v_ego + speed_ahead_levels[eco_level - 1] * CV_MPH_TO_MS)
  if not caps:
    return None
  return min(caps)


def tap_gap_multiplier(max_accel):
  """Slower max-accel setting means a longer gap between 1 mph taps. Clamped
  so a silly parameter can never freeze or flip the ramp."""
  if max_accel <= 0:
    return 1.0
  return min(4.0, max(1.0, JVE_STANDARD_ACCEL / max_accel))


def follow_bar_target(speed_ms, s12, s23, s34):
  """Gap-bar index (0-3) the auto-follow feature wants at this speed.
  Below the first threshold: closest gap. Above the last: farthest."""
  if speed_ms < s12:
    return 0
  if speed_ms < s23:
    return 1
  if speed_ms < s34:
    return 2
  return 3


def curve_limit_speed(v_ego, curv, ratio, drop_off):
  """Speed (m/s) the road curvature allows, mirroring the old beta's planner
  clamp. Returns None when the curvature or speed range makes it meaningless."""
  if not math.isfinite(curv) or curv <= 1e-4:
    return None
  a_y_max = 2.975 - v_ego * 0.0375
  if a_y_max <= 0:
    return None
  if abs(drop_off - 2.0) > 1e-6:
    a_y_max = math.sqrt(a_y_max) ** drop_off
  v_curve = math.sqrt(a_y_max / max(curv, 1e-4))
  if not math.isfinite(v_curve):
    return None
  return v_curve * ratio