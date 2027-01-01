"""Checks for street_cache parsing and speed-limit matching. Run: python openpilot/selfdrive/navigation/test_street_cache.py"""
import sys
import tempfile
import types
from pathlib import Path

import numpy as np

# street_cache only needs PC and Paths from hardware, which otherwise pulls in
# cereal/capnp. Stub them so this runs anywhere.
_hardware = types.ModuleType("openpilot.common.hardware")
_hardware.PC = True
sys.modules["openpilot.common.hardware"] = _hardware
_hw = types.ModuleType("openpilot.common.hardware.hw")
_hw.Paths = types.SimpleNamespace(comma_home=lambda: "/tmp")
sys.modules["openpilot.common.hardware.hw"] = _hw

from openpilot.selfdrive.navigation import street_cache


def _save_test_cache(path: Path, starts, ends, names, speeds, ranks):
  np.savez_compressed(
    path,
    starts=np.asarray(starts, np.float64),
    ends=np.asarray(ends, np.float64),
    names=np.asarray(names),
    speeds=np.asarray(speeds, np.int16),
    ranks=np.asarray(ranks, np.int16),
  )


def test_speed_parsing():
  assert street_cache._speed_mph(None) == 0
  assert street_cache._speed_mph("US:urban") == 0
  assert street_cache._speed_mph("65 mph") == 65
  assert street_cache._speed_mph("100") == 62  # km/h
  assert street_cache._speed_mph("3") == 0
  assert street_cache._speed_mph("120 mph") == 0


def test_parse_ways():
  mainline = {
    "tags": {"highway": "motorway", "ref": "I 95", "maxspeed": "65 mph"},
    "geometry": [{"lat": 26.0, "lon": -80.0}, {"lat": 26.01, "lon": -80.0}],
  }
  unnamed = {
    "tags": {"highway": "service", "maxspeed": "25 mph"},
    "geometry": [{"lat": 26.1, "lon": -80.0}, {"lat": 26.11, "lon": -80.0}],
  }
  ways = street_cache._parse_ways([mainline, unnamed])
  name, points, speed, rank = ways[0]
  assert name == "I 95"
  assert speed == 65
  assert rank == 4
  assert len(points) == 2
  name, _points, speed, rank = ways[1]
  assert name == ""
  assert speed == 25
  assert rank == 0


def test_rank_fallback():
  # Closest segment is a speed-0 motorway_link ramp; the mainline is 11 m away.
  with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "street_names.npz"
    _save_test_cache(
      path,
      starts=[(0.00005, 0.0), (0.0001, -0.0002)],
      ends=[(-0.00005, 0.0), (0.0001, 0.0002)],
      names=["", "I 95"],
      speeds=[0, 65],
      ranks=[3, 4],
    )
    street_cache._cache = None
    street_cache._mtime = None
    street_cache.cache_path = lambda: path
    assert street_cache.nearest_limit(-0.0, 0.0) == 65


def test_too_far_is_zero():
  with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "street_names.npz"
    _save_test_cache(
      path,
      starts=[(0.0003, -0.0002)],
      ends=[(0.0003, 0.0002)],  # ~33 m north: out of reach
      names=["I 95"],
      speeds=[65],
      ranks=[4],
    )
    street_cache._cache = None
    street_cache._mtime = None
    street_cache.cache_path = lambda: path
    assert street_cache.nearest_limit(-0.0, 0.0) == 0


def test_old_cache_without_ranks():
  # A cache saved before ranks existed must still load and match.
  with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "street_names.npz"
    np.savez_compressed(
      path,
      starts=np.asarray([(0.00005, 0.0)], np.float64),
      ends=np.asarray([(-0.00005, 0.0)], np.float64),
      names=np.asarray(["Main St"]),
      speeds=np.asarray([30], np.int16),
    )
    street_cache._cache = None
    street_cache._mtime = None
    street_cache.cache_path = lambda: path
    assert street_cache.nearest_limit(-0.0, 0.0) == 30


def test_nearest_with_speed_wins():
  # Both segments have speed: the geometrically nearest one is used.
  with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "street_names.npz"
    _save_test_cache(
      path,
      starts=[(0.00005, 0.0), (0.0001, -0.0002)],
      ends=[(-0.00005, 0.0), (0.0001, 0.0002)],
      names=["", "I 95"],
      speeds=[35, 65],
      ranks=[3, 4],
    )
    street_cache._cache = None
    street_cache._mtime = None
    street_cache.cache_path = lambda: path
    assert street_cache.nearest_limit(-0.0, 0.0) == 35


if __name__ == "__main__":
  tests = [value for key, value in sorted(globals().items()) if key.startswith("test_")]
  for test in tests:
    test()
    print(f"{test.__name__} passed")
  print(f"{len(tests)} tests passed")
