import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from opendbc.car import structs
from opendbc.car.honda.tests.test_angleptm import interface
from opendbc.car.honda.meps.modified_eps import lane_change_nudge_torque
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle
from openpilot.selfdrive.modeld.honda_angle_lookahead import angle_manual_lookahead, lateral_model_times, lateral_smooth_seconds, timed_action_head
from openpilot.selfdrive.ui.sunnypilot.honda_angle import available, OPTIONS


class TestHondaAngle(unittest.TestCase):
  def test_controller(self):
    ci = interface()
    cp = ci.CP.as_reader()
    vm = VehicleModel(cp)
    lac = LatControlAngle(cp, ci.CP_SP, ci, 0.01)
    state = structs.CarState(vEgo=18., steeringAngleDeg=2.)
    lp = SimpleNamespace(roll=0., angleOffsetDeg=0.3)
    def run(active, limited):
      return lac.update(active, state, vm, lp, limited, 0.002, None, False, 0.1)
    self.assertEqual(run(False, False)[1], 2.)
    for _ in range(150):
      torque, angle, log = run(True, False)
    self.assertEqual(torque, 0.)
    self.assertAlmostEqual(angle, math.degrees(vm.get_steer_from_curvature(-0.002, 18., 0.)) + 0.3)
    self.assertFalse(log.saturated)
    for _ in range(150):
      _, _, log = run(True, True)
    self.assertTrue(log.saturated)
    self.assertIsNotNone(lane_change_nudge_torque(cp))

  def test_settings(self):
    active, off, stock = interface().CP, interface(enabled=False).CP, interface(None).CP
    self.assertTrue(available(active))
    self.assertTrue(available(off))
    self.assertFalse(available(stock))
    self.assertIsNone(lane_change_nudge_torque(off))
    self.assertEqual(lateral_smooth_seconds(active, 0.), 0.1)
    self.assertEqual(lateral_smooth_seconds(off, 0.2), 0.2)
    self.assertEqual([o.label(0) for o in OPTIONS], ["0 mph", "Off", "Automatic"])
    params = Mock()
    for value in [None, 0, -5, 401, 33, "150", True]:
      params.get.return_value = value
      self.assertIsNone(angle_manual_lookahead(params, active))
    params.get.return_value = 150
    self.assertEqual(angle_manual_lookahead(params, active), 0.15)
    self.assertIsNone(angle_manual_lookahead(params, off))
    self.assertIsNone(angle_manual_lookahead(params, stock))

  def test_action_heads(self):
    for model in [SimpleNamespace(npy={"action_t": 0}, output_slices={"action": 0}),
                  SimpleNamespace(numpy_inputs={"action_t": 0}, policy_output_slices={"action": 0}),
                  SimpleNamespace(numpy_inputs={"action_t": 0}, vision_output_slices={"action": 0})]:
      self.assertTrue(timed_action_head(model))
    self.assertFalse(timed_action_head(SimpleNamespace(npy={"action_t": 0}, output_slices={"plan": 0})))
    self.assertEqual(lateral_model_times(0.15, True, 0.2, 0.05, 0.), (0.15, 0.15))
    self.assertEqual(lateral_model_times(0.15, False, 0.2, 0.05, 0.), (0.2, 0.25))
