"""Issue #305: distrust_pose_msg floors the cameraOdometry stds after a Jetlink handover and leaves valid alone."""
import pytest

from openpilot.selfdrive.modeld.fill_model_msg import (HANDOVER_DISTRUST_FRAMES, HANDOVER_ROT_STD, HANDOVER_TRANS_STD,
                                                       distrust_pose_msg)


@pytest.fixture
def msg():
  try:
    from openpilot.cereal import messaging
    return messaging.new_message("cameraOdometry")
  except ImportError:  # msgq's native _ipc is not importable on every host (e.g. the Mac); the capnp event is the same builder
    from openpilot.cereal import log
    event = log.Event.new_message()
    event.init("cameraOdometry")
    return event


def test_constants():
  assert (HANDOVER_DISTRUST_FRAMES, HANDOVER_TRANS_STD, HANDOVER_ROT_STD) == (10, 3.0, 0.5)


@pytest.mark.parametrize("valid", [True, False])
def test_low_stds_raised_larger_kept_valid_untouched(msg, valid):
  msg.valid = valid
  msg.cameraOdometry.transStd = [0.04, 5.0, 3.0]
  msg.cameraOdometry.rotStd = [0.01, 0.9, 0.5]
  distrust_pose_msg(msg)
  assert list(msg.cameraOdometry.transStd) == pytest.approx([3.0, 5.0, 3.0])
  assert list(msg.cameraOdometry.rotStd) == pytest.approx([0.5, 0.9, 0.5])
  assert msg.valid is valid
