from unittest.mock import patch

from openpilot.system.updated import updated
from openpilot.system.version import RELEASE_BRANCHES


def test_c3_release_branch_routing():
  assert "release-tici" in RELEASE_BRANCHES

  with patch.object(updated, "Params") as params_cls, \
       patch.object(updated, "get_branch", return_value="release3"):
    params_cls.return_value.get.return_value = None

    with patch.object(updated.HARDWARE, "get_device_type", return_value="tici"):
      assert updated.Updater().target_branch == "release-tici"

    with patch.object(updated.HARDWARE, "get_device_type", return_value="tizi"):
      assert updated.Updater().target_branch == "release3"
