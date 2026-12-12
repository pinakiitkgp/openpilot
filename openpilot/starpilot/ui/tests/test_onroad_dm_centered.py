import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.selfdrive.ui.mici.onroad.driver_state import DriverStateRenderer
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.starpilot.ui.onroad_dm import LargeDriverStateRenderer, StableDriverStateRenderer, centered_pose

# What a 10th-gen Accord driver looking at the road measured on two drives: 13.5 deg of yaw, 2.5 to 5 deg of pitch.
PITCH_OFFSET, YAW_OFFSET = math.radians(4.0), math.radians(13.5)


def pose(pitch, yaw, calibrated=True, **changes):
  values = {"pitch": pitch, "yaw": yaw, "calibrated": calibrated, "pitchCalib": NS(offset=PITCH_OFFSET), "yawCalib": NS(offset=YAW_OFFSET)}
  values.update(changes)
  return NS(**values)


def stock_driver_data(renderer):
  """The stock renderer's two pose lines, without its camera and policy reads."""
  monitor = ui_state.sm['driverMonitoringState']
  renderer._is_rhd = monitor.isRHD
  renderer._face_pitch = monitor.visionPolicyState.pose.pitch + math.radians(6)
  renderer._face_yaw = monitor.visionPolicyState.pose.yaw * (1 if renderer._is_rhd else -1)
  return 'driver data'


def drawn(renderer_class, head, *, rhd=False):
  renderer = renderer_class.__new__(renderer_class)
  monitor = NS(isRHD=rhd, visionPolicyState=NS(pose=head))
  with patch.object(ui_state, 'sm', {'driverMonitoringState': monitor}), \
       patch.object(DriverStateRenderer, 'get_driver_data', stock_driver_data):
    result = renderer.get_driver_data()
  assert result == 'driver data'
  return renderer._face_pitch, renderer._face_yaw


class TestCenteredIndicator(unittest.TestCase):
  def test_centered_pose_is_the_angle_from_the_learned_straight_ahead(self):
    pitch, yaw = centered_pose(pose(PITCH_OFFSET + 0.02, YAW_OFFSET - 0.05))
    self.assertAlmostEqual(pitch, 0.02)
    self.assertAlmostEqual(yaw, -0.05)

  def test_centered_pose_waits_for_calibration_and_refuses_bad_data(self):
    self.assertIsNone(centered_pose(pose(0.1, 0.2, calibrated=False)))
    self.assertIsNone(centered_pose(pose(0.1, 0.2, calibrated=1)))  # only a real True counts
    self.assertIsNone(centered_pose(NS(pitch=0.1, yaw=0.2)))  # older message without the calibration fields
    self.assertIsNone(centered_pose(pose(float('nan'), 0.2)))
    self.assertIsNone(centered_pose(pose(0.1, 0.2, yawCalib=NS(offset=float('inf')))))
    self.assertIsNone(centered_pose(pose(0.1, 0.2, pitchCalib=NS(offset=None))))

  def test_looking_at_the_road_points_to_the_top_once_calibrated(self):
    for renderer_class in (StableDriverStateRenderer, LargeDriverStateRenderer):
      with self.subTest(renderer=renderer_class.__name__):
        pitch, yaw = drawn(renderer_class, pose(PITCH_OFFSET, YAW_OFFSET))
        self.assertAlmostEqual(pitch, math.radians(6))
        self.assertAlmostEqual(yaw, 0.0)
        self.assertAlmostEqual(math.degrees(math.atan2(pitch * 2, yaw)), 90.0)  # the stock direction formula: straight up

  def test_before_calibration_the_drawing_is_the_stock_one(self):
    head = pose(PITCH_OFFSET, YAW_OFFSET, calibrated=False)
    self.assertEqual(drawn(StableDriverStateRenderer, head), (PITCH_OFFSET + math.radians(6), -YAW_OFFSET))
    self.assertEqual(drawn(StableDriverStateRenderer, head, rhd=True), (PITCH_OFFSET + math.radians(6), YAW_OFFSET))
    # the large layout always mirrors yaw, right-hand drive or not
    self.assertEqual(drawn(LargeDriverStateRenderer, head), (PITCH_OFFSET + math.radians(6), -YAW_OFFSET))
    self.assertEqual(drawn(LargeDriverStateRenderer, head, rhd=True), (PITCH_OFFSET + math.radians(6), -YAW_OFFSET))

  def test_calibrated_yaw_keeps_each_layouts_direction(self):
    head = pose(PITCH_OFFSET + 0.03, YAW_OFFSET + 0.10)
    for renderer_class, rhd, sign in ((StableDriverStateRenderer, False, -1), (StableDriverStateRenderer, True, 1),
                                      (LargeDriverStateRenderer, False, -1), (LargeDriverStateRenderer, True, -1)):
      with self.subTest(renderer=renderer_class.__name__, rhd=rhd):
        pitch, yaw = drawn(renderer_class, head, rhd=rhd)
        self.assertAlmostEqual(pitch, 0.03 + math.radians(6))
        self.assertAlmostEqual(yaw, sign * 0.10)


if __name__ == '__main__':
  unittest.main()
