"""Exercise both action paths using the parsed layout shared by the two model runners."""
from functools import partial
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log, messaging
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value
from openpilot.selfdrive.modeld.modeld import get_action_from_model
from openpilot.sunnypilot.modeld_v2.blendful import Blendful
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.sunnypilot.modeld_v2.modeld import ModelState
from openpilot.sunnypilot.modeld_v2.tests.test_blendful import frame


class TestBlendfulRunners(OpenpilotTestCase):
  @parameterized.expand([
    ("default", "action"), ("default", "plan"), ("custom", "action"), ("custom", "plan"),
    ("legacy", "plan"), ("legacy", "desired_curvature"), ("custom", "planplus"),
  ], ids=lambda runner, head: f"{runner}_{head}")
  def test_blendful_action(self, runner, head):
    output = frame(center=0.35)
    plan = np.zeros((1, ModelConstants.IDX_N, 15))
    plan[:, :, :3] = output['plan']
    plan[:, :, 3] = 20.
    plan[:, :, 6] = 0.5
    output['plan'] = plan
    if head == "action":
      output['action'] = np.array([[0.04, 0.5, 0., 0.]], dtype=np.float32)
    elif head == "desired_curvature":
      output['desired_curvature'] = np.array([[0.0001]])
    elif head == "planplus":
      output['planplus'] = np.zeros_like(plan)
      output['planplus'][:, :, 11] = 0.001

    if runner == "default":
      run = partial(get_action_from_model, lat_smooth=0.1)
    else:
      state = SimpleNamespace(constants=ModelConstants, mlsim=False, generation=9 if runner == "legacy" else 12,
                              LAT_SMOOTH_SECONDS=0.1, LONG_SMOOTH_SECONDS=0.3, MIN_LAT_CONTROL_SPEED=0.3, PLANPLUS_CONTROL=0.75)
      run = partial(ModelState.get_action_from_model, state)

    bf = Blendful()
    sp = messaging.new_message('modelDataV2SP').modelDataV2SP
    previous = log.ModelDataV2.Action()
    for enabled in (False, True, False):
      args = (output, previous, 0.25, 0.45, 20.)
      baseline = run(*args)
      action = run(*args, blendful=partial(bf.update, output, 20., True, enabled=enabled))
      bf.fill(action, sp)
      msg = messaging.new_message('modelV2')
      msg.modelV2.action = action
      with log.Event.from_bytes(msg.to_bytes()) as received:
        assert received.modelV2.action.blendfulActive == enabled
      assert action.desiredAcceleration == baseline.desiredAcceleration
      assert action.shouldStop == baseline.shouldStop
      if enabled:
        assert sp.blendfulTrust > 0. and sp.blendfulCurvature > 0.
        assert action.desiredCurvature > baseline.desiredCurvature
        tau = 0. if runner == "legacy" else 0.1
        expected = smooth_value(sp.modelCurvature + sp.blendfulCurvature, previous.desiredCurvature, tau)
        np.testing.assert_allclose(action.desiredCurvature, expected, rtol=1e-6, atol=1e-12)
      else:
        assert action.desiredCurvature == baseline.desiredCurvature
        assert sp.blendfulTrust == sp.blendfulCurvature == 0.
      previous = action
