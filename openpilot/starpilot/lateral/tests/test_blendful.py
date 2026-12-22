"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.starpilot.lateral.blendful import Blendful, blendful_model_driving, custom_model_driving
from openpilot.selfdrive.modeld.constants import ModelConstants

X = np.array(ModelConstants.X_IDXS)
BUILD, RELEASE = 0.5, 2.0


def frame(center=0.0, plan=0.0, k=0.0, probs=(0.9, 0.9), stds=(0.1, 0.1), width=3.5):
  road = k * X ** 2 / 2
  lines = np.zeros((1, 4, 33, 2))
  lane_stds = np.ones((1, 4, 33, 2))
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[0, i, :, 0] = road + center + off
  lane_stds[0, 1, :, 0], lane_stds[0, 2, :, 0] = stds
  lane_probs = np.zeros((1, 8))
  lane_probs[0, 3], lane_probs[0, 5] = probs
  path = np.zeros((1, 33, 3))
  path[0, :, 0] = X
  path[0, :, 1] = road + plan * np.clip(X / 10, 0, 1)
  return {'lane_lines': lines, 'lane_lines_stds': lane_stds, 'lane_lines_prob': lane_probs, 'plan': path}


def drive(bf, seconds, v=20.0, k=0.0, **kw):
  out = [bf.update(frame(k=k, **kw), v, True, k) for _ in range(int(seconds / DT_MDL))]
  return np.array(out) * v ** 2  # m/s^2


class TestBlendful(OpenpilotTestCase):
  def setup_method(self):
    self.bf = Blendful()

  def test_centered_adds_nothing(self):
    push = drive(self.bf, 5.0)
    assert self.bf.trust > 0.9
    assert np.abs(push).max() < 1e-3

  def test_pulls_toward_lane_center(self):
    push = drive(self.bf, 5.0, center=0.5)
    assert push[-1] > 0.02  # + y side, where the lane center is
    assert self.bf.trust > 0.9
    assert np.all(np.diff(push) <= BUILD * DT_MDL + 1e-9)

  def test_flipping_sides_builds_slowly(self):
    k = 0.002  # 0.8 m/s^2 at 20 m/s
    drive(self.bf, 5.0, k=k, center=0.5)
    push = drive(self.bf, 5.0, k=k, center=-0.5)
    rate = np.diff(push) / DT_MDL
    assert push[-1] < 0
    assert np.all(rate >= -RELEASE - 1e-6)
    assert np.all(rate[push[:-1] <= 0] >= -BUILD - 1e-6)  # once past zero it builds
    crossing = push[1:][(push[:-1] > 0) & (push[1:] <= 0)]
    assert len(crossing) and np.all(crossing >= -BUILD * DT_MDL - 1e-9)

  def test_weak_lines_drive_laneless(self):
    clear = drive(Blendful(), 5.0, center=0.5)[-1]
    faint = Blendful()
    push = drive(faint, 5.0, center=0.5, probs=(0.1, 0.1))
    assert faint.trust < 0.25 and abs(push[-1]) < 0.25 * clear  # faint lines = trust and push scale down
    blurry = Blendful()
    push = drive(blurry, 5.0, center=0.5, stds=(0.8, 0.8))
    assert blurry.trust == 0.0 and np.abs(push).max() < 1e-6  # lines too uncertain = laneless

  def test_lone_line_holds_through_a_blink_in_a_curve(self):
    k, v = 1 / 20, 6.0
    drive(self.bf, 6.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
    before = self.bf.trust
    drive(self.bf, 0.25, v=v, k=k, plan=0.4, probs=(0.1, 0.05), stds=(1.0, 0.1))
    bottom = self.bf.trust
    drive(self.bf, 2.0, v=v, k=k, plan=0.4, probs=(0.9, 0.05))
    assert before > 0.5
    assert bottom > 0.5 * before  # keeps latched through flicker
    assert self.bf.trust > 0.85 * before

  def test_yields_when_the_model_goes_around(self):
    drive(self.bf, 6.0)
    push = drive(self.bf, 3.0, plan=0.8)
    assert self.bf.going_around
    assert self.bf.trust < 0.05
    assert abs(push[-1]) < 0.01

  def test_fit_does_not_grow_while_trust_falls(self):
    drive(self.bf, 5.0, center=0.3)
    for i in range(40):
      dk, trust = self.bf.dk, self.bf.trust
      p = 0.9 - 0.02 * i
      self.bf.update(frame(center=0.3, plan=-0.02 * i, probs=(p, p)), 20.0, True, 0.0)
      if self.bf.trust < trust:
        assert abs(self.bf.dk) <= abs(dk) + 1e-12

  def test_toggle_off_returns_zero_and_resets(self):
    drive(self.bf, 5.0, center=0.5)
    assert self.bf.curvature != 0.0
    assert self.bf.update(frame(center=0.5), 20.0, True, 0.0, enabled=False) == 0.0
    assert self.bf.curvature == 0.0 and self.bf.trust == 0.0

  def test_fades_below_min_speed(self):
    drive(self.bf, 5.0, v=10.0, center=0.5)
    start = self.bf.curvature
    out = np.array([self.bf.update(frame(center=0.5), 4.0, True, 0.0) for _ in range(100)])
    assert self.bf.trust == 0.0
    assert abs(out[0]) < abs(start)
    assert abs(out[-1]) < 1e-6


class TestBlendfulExclusion(OpenpilotTestCase):
  """Lane Centering yields only while modeld's starpilotBlendfulState says Blendful is really running."""

  NOW = 10_000_000_000

  def make_sm(self, enabled=None, age_ns=10_000_000, valid=True):
    from types import SimpleNamespace
    if enabled is None:
      return {"valid": {}, "logMonoTime": {}, "state": {}}
    return {"valid": {"starpilotBlendfulState": valid}, "logMonoTime": {"starpilotBlendfulState": self.NOW - age_ns},
            "state": {"starpilotBlendfulState": SimpleNamespace(enabled=enabled)}}

  def running(self, **kwargs):
    from openpilot.starpilot.lateral.lane_runtime import blendful_running

    class SM(dict):
      pass
    parts = self.make_sm(**kwargs)
    sm = SM(parts["state"])
    sm.valid, sm.logMonoTime = parts["valid"], parts["logMonoTime"]
    return blendful_running(sm, self.NOW)

  def test_enabled_message_means_running(self):
    assert self.running(enabled=True)

  def test_disabled_message_means_not_running(self):
    assert not self.running(enabled=False)

  def test_missing_stale_future_invalid_message_means_not_running(self):
    assert not self.running()
    assert not self.running(enabled=True, age_ns=2_000_000_000)
    assert not self.running(enabled=True, age_ns=-1_000_000)
    assert not self.running(enabled=True, valid=False)

  def sample(self, blendful_param, **kwargs):
    import tempfile
    from types import SimpleNamespace
    from openpilot.common.params import Params
    from openpilot.starpilot.lateral.lane_runtime import LaneCenteringHost
    from openpilot.starpilot.lateral.lane_centering import LaneCenteringSettings

    parts = self.make_sm(**kwargs)

    class SM(dict):
      def all_checks(self, names=None):
        return True
      all_alive = all_valid = all_freq_ok = all_checks

    sm = SM(parts["state"])
    sm["carState"] = SimpleNamespace(canValid=True, canTimeout=False)
    sm.valid = parts["valid"]
    sm.logMonoTime = dict(parts["logMonoTime"])
    for name in ("carState", "selfdriveState", "modelV2", "vehicleParameters"):
      sm.logMonoTime[name] = self.NOW - 1_000_000
    with tempfile.TemporaryDirectory() as directory:
      params = Params(directory)
      params.put_bool("Blendful", blendful_param, block=True)
      host = LaneCenteringHost(params, settings_reader=lambda: LaneCenteringSettings(True))
      request = host.sample(sm, now_ns=self.NOW, lateral_active=True, longitudinal_active=False)
      return request, host.last_refusal

  def test_lane_centering_host_yields_while_blendful_running(self):
    request, refusal = self.sample(True, enabled=True)
    self.assertIsNone(request)
    self.assertEqual(refusal, "blendful_active")

  def test_blendful_param_on_but_not_running_does_not_block(self):
    request, refusal = self.sample(True, enabled=False)
    self.assertIsNotNone(request, refusal)

  def test_missing_message_does_not_block(self):
    request, refusal = self.sample(True)
    self.assertIsNotNone(request, refusal)

  def test_both_params_on_runs_lane_centering(self):
    # modeld publishes enabled=False when LaneCentering is on, whatever the Blendful param says
    request, refusal = self.sample(True, enabled=False)
    self.assertIsNotNone(request, refusal)


class TestBlendfulFeedbackEnabled(OpenpilotTestCase):
  def test_feedback_message_publishes_enabled(self):
    from openpilot.starpilot.lateral.blendful_feedback import feedback_message
    bf = Blendful()
    assert feedback_message(bf, model_valid=True, model_mono_time=1, enabled=True).starpilotBlendfulState.enabled is True
    assert feedback_message(bf, model_valid=True, model_mono_time=1, enabled=False).starpilotBlendfulState.enabled is False
    assert feedback_message(bf, model_valid=True, model_mono_time=1).starpilotBlendfulState.enabled is False



class _Model:
  def __init__(self, model_id=None, state=None):
    if model_id is not None:
      self.model_id = model_id
    if state is not None:
      self.big_model_state = state


class _Raises:
  def __getattr__(self, name):
    raise RuntimeError(name)


class TestCustomModelDriving(OpenpilotTestCase):
  DEFAULTS = ("default-small", "bundled-current")

  def check(self, model, jetlink=None):
    return custom_model_driving(model, jetlink, self.DEFAULTS)

  def test_picker_models(self):
    self.assertTrue(self.check(_Model("custom-lateral")))
    self.assertFalse(self.check(_Model("default-small")))
    self.assertFalse(self.check(_Model("bundled-current")))
    self.assertFalse(self.check(_Model()))

  def test_jetlink_big_model_running(self):
    big = _Model(state="running")
    self.assertTrue(self.check(big, big))

  def test_jetlink_not_handed_over(self):
    for state in ("ready", "joining"):
      joining = _Model("default-small", state)
      self.assertFalse(self.check(joining, joining))

  def test_jetlink_joining_with_custom_small(self):
    joining = _Model("custom-lateral", "joining")
    self.assertTrue(self.check(joining, joining))

  def test_running_state_ignored_without_jetlink_model(self):
    self.assertFalse(self.check(_Model(state="running"), None))
    self.assertFalse(self.check(_Model(state="running"), _Model(state="running")))

  def test_never_raises(self):
    broken = _Raises()
    self.assertFalse(self.check(broken))
    self.assertFalse(self.check(broken, broken))


class TestBlendfulModelGate(OpenpilotTestCase):
  """modeld's gate: every picker model, Scarab (ch3, the shipped default) included; the bundled big ModelState is not."""

  def test_scarab_and_custom_models_drive_blendful(self):
    from openpilot.starpilot.models.catalog import DEFAULT_SMALL
    self.assertEqual(DEFAULT_SMALL, "ch3")
    for model_id in (DEFAULT_SMALL, "rdf43", "cheddar", "custom-lateral"):
      self.assertTrue(blendful_model_driving(_Model(model_id), None), model_id)

  def test_bundled_big_and_unidentified_models_stay_off(self):
    from openpilot.starpilot.models.catalog import BUNDLED_CURRENT
    self.assertFalse(blendful_model_driving(_Model(BUNDLED_CURRENT), None))
    self.assertFalse(blendful_model_driving(_Model(), None))
    self.assertFalse(blendful_model_driving(_Raises(), None))

  def test_jetlink_unchanged(self):
    big = _Model(state="running")
    self.assertTrue(blendful_model_driving(big, big))
    joining = _Model("ch3", "joining")
    self.assertTrue(blendful_model_driving(joining, joining))  # the small model drives until the handover
    self.assertFalse(blendful_model_driving(_Model(state="ready"), _Model(state="ready")))


# Scarab's output layout, read from the metadata of the shipped artifact
# (selfdrive/modeld/models/ch3_driving_tinygrad.pkl, output_slices).
SCARAB_OUTPUT_SLICES = {
  'lane_lines': slice(0, 528), 'lane_lines_prob': slice(528, 536), 'road_edges': slice(536, 800),
  'meta': slice(800, 855), 'desire_pred': slice(855, 887), 'pose': slice(887, 899),
  'wide_from_device_euler': slice(899, 905), 'road_transform': slice(905, 917), 'plan': slice(917, 1907),
  'lead': slice(1907, 2051), 'lead_prob': slice(2051, 2054), 'desire_state': slice(2054, 2062),
  'action': slice(2062, 2066), 'hidden_state': slice(2066, 2578), 'pad': slice(2578, 2580),
}
SCARAB_OUTPUT_WIDTH = 2580


def scarab_outputs(center=0.0, k=0.0, plan=0.0, probs=(0.9, 0.9), line_std=0.1, width=3.5, v=20.0):
  """A raw Scarab output vector for one road, run through the catalog runner's parser (what modeld hands Blendful)."""
  from openpilot.starpilot.models.parser import Parser
  raw = np.zeros(SCARAB_OUTPUT_WIDTH, dtype=np.float32)
  road = k * X ** 2 / 2
  n = ModelConstants.NUM_LANE_LINES * ModelConstants.IDX_N * ModelConstants.LANE_LINES_WIDTH
  lines = np.zeros((ModelConstants.NUM_LANE_LINES, ModelConstants.IDX_N, ModelConstants.LANE_LINES_WIDTH))
  for i, off in enumerate((-1.5 * width, -width / 2, width / 2, 1.5 * width)):
    lines[i, :, 0] = road + center + off
  raw[0:n] = lines.ravel()
  raw[n:2 * n] = np.log(line_std)
  logits = np.full(8, -5.0)
  logits[3], logits[5] = np.log(np.array(probs) / (1 - np.array(probs)))
  raw[528:536] = logits
  plan_mu = np.zeros((ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH))
  plan_mu[:, 0] = X
  plan_mu[:, 1] = road + plan * np.clip(X / 10, 0, 1)
  raw[917:917 + plan_mu.size] = plan_mu.ravel()
  raw[2062:2064] = (k * v ** 2, 0.0)  # v16 action: lateral accel, accel
  sliced = {key: raw[np.newaxis, section].copy() for key, section in SCARAB_OUTPUT_SLICES.items()}
  return Parser().parse_outputs(sliced)


class TestBlendfulScarabOutputs(OpenpilotTestCase):
  """Blendful on what Scarab really emits: the v16 catalog layout through the catalog parser and action path."""

  def run_scarab(self, seconds, v=20.0, **kw):
    from functools import partial
    from openpilot.cereal import log
    from openpilot.starpilot.models.runner import action_from_outputs
    bf, previous, out = Blendful(), log.ModelDataV2.Action(), []
    outputs = scarab_outputs(v=v, **kw)
    for _ in range(int(seconds / DT_MDL)):
      previous = action_from_outputs(outputs, "v16", previous, 0.3, 0.3, v, 0.0, 0.3,
                                     partial(bf.update, outputs, v, True, enabled=True))
      out.append((bf.curvature, previous.desiredCurvature))
    return bf, np.array(out)

  def test_parsed_shapes_are_what_blendful_reads(self):
    outputs = scarab_outputs()
    self.assertEqual(outputs['lane_lines'].shape, (1, 4, 33, 2))
    self.assertEqual(outputs['lane_lines_stds'].shape, (1, 4, 33, 2))
    self.assertEqual(outputs['lane_lines_prob'].shape, (1, 8))
    self.assertEqual(outputs['plan'].shape, (1, 33, ModelConstants.PLAN_WIDTH))
    np.testing.assert_allclose(outputs['lane_lines_prob'][0, 1::2][1:3], (0.9, 0.9), atol=1e-5)
    np.testing.assert_allclose(outputs['lane_lines_stds'][0, 1, :, 0], 0.1, rtol=1e-5)

  def test_centered_scarab_adds_nothing(self):
    bf, out = self.run_scarab(5.0)
    self.assertGreater(bf.trust, 0.9)
    self.assertLess(np.abs(out[:, 0]).max() * 20.0 ** 2, 1e-3)
    self.assertTrue(np.isfinite(out).all())

  def test_scarab_off_center_pulls_back_gently(self):
    v = 20.0
    bf, out = self.run_scarab(5.0, v=v, center=0.5)
    push = out[:, 0] * v ** 2
    self.assertTrue(np.isfinite(out).all())
    self.assertGreater(push[-1], 0.02)  # toward the lane center (+y)
    self.assertLess(push.max(), 0.6)  # a nudge, not a swerve
    self.assertTrue(np.all(np.diff(push) <= BUILD * DT_MDL + 1e-6))  # 0.5 m/s^3 build limit
    self.assertAlmostEqual(out[-1, 1], out[-1, 0], places=6)  # Scarab's own curvature is 0 here; the action adds it

  def test_scarab_in_a_curve_is_finite_and_bounded(self):
    v, k = 25.0, 1 / 500
    _, out = self.run_scarab(6.0, v=v, k=k, center=-0.3)
    self.assertTrue(np.isfinite(out).all())
    self.assertLess(np.abs(out[:, 0]).max() * v ** 2, 0.6)

  def test_scarab_faint_lines_stay_laneless(self):
    bf, out = self.run_scarab(5.0, center=0.5, probs=(0.1, 0.1))
    self.assertLess(bf.trust, 0.25)
    bf, out = self.run_scarab(5.0, center=0.5, line_std=0.8)
    self.assertEqual(bf.trust, 0.0)
    self.assertLess(np.abs(out[:, 0]).max(), 1e-9)

  def test_same_road_same_answer_as_the_unit_frames(self):
    """The Scarab-parsed input and the hand-built frame() of the same road give Blendful the same answer."""
    a, b = Blendful(), Blendful()
    parsed = scarab_outputs(center=0.4)
    hand = frame(center=0.4)
    for _ in range(int(4.0 / DT_MDL)):
      ka = a.update(parsed, 20.0, True, 0.0)
      kb = b.update(hand, 20.0, True, 0.0)
    self.assertAlmostEqual(ka, kb, delta=1e-4 / 20.0 ** 2)
