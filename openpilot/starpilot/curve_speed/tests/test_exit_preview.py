from dataclasses import replace
from types import SimpleNamespace as NS
import unittest

from openpilot.starpilot.curve_speed.exit_preview import ExitEvidence, ExitPreview, observe_exit
from openpilot.starpilot.curve_speed.runtime import DriverEvent, Frame, Runtime
from openpilot.starpilot.curve_speed.target import CurveProfile

BASE = 10_000_000_000
STEP = 50_000_000
OFFSET = 25_000_000_000


def evidence(n, **values):
  return replace(ExitEvidence(n, BASE + n * STEP, True, False, 1., .9, False, 7., True, True, True), **values)


def frame(n):
  obs = evidence(n)
  now = obs.camera_ns + STEP
  return Frame(now, now, True, CurveProfile((0., .001), (0., 200.), now), True, True, True, False, 34., 33., 0.,
               False, True, False, False, drive_id=1, following_lead=False, camera_offset_ns=OFFSET,
               exit_evidence=replace(obs, camera_ns=obs.camera_ns + OFFSET))


def runtime():
  rt = Runtime(enabled=True)
  rt.entry_lateral_accel = 2.8
  rt.preview = ExitPreview()
  return rt


class TestExitPreview(unittest.TestCase):
  def test_projection_compares_equal_distances(self):
    grid = [6. * i for i in range(33)]
    lines = [NS(x=grid, y=[y] * 33) for y in (-5., -1.8, 1.8, 5., -8., 5.)]
    lines[5].y[-1] = 6.
    state = NS(rightBlinker=True, leftBlinker=False)
    model = NS(frameId=4, meta=NS(laneChangeState='off', laneChangeDirection='none'),
               laneLines=lines[:4], roadEdges=lines[4:], laneLineProbs=[.8, .95, .98, .02], roadEdgeStds=[.5, .5],
               position=NS(x=[10. * i for i in range(33)], y=[i * .05 for i in range(33)]),
               velocity=NS(x=[33.] * 30 + [26.] * 3), orientationRate=NS(z=[0.] * 25 + [.03] * 8),
               orientation=NS(z=[0.] * 25 + [.05] * 8))
    profile = CurveProfile.from_model(model, BASE)
    obs = observe_exit(model, profile, state, BASE)
    self.assertAlmostEqual(obs.shift, .96)
    self.assertTrue(obs.credible)
    state.leftBlinker = True
    self.assertIsNone(observe_exit(model, profile, state, BASE))
    state.leftBlinker = False
    model.laneLineProbs[3] = .9
    self.assertFalse(observe_exit(model, profile, state, BASE).credible)
    model.laneLineProbs[3] = float('nan')
    self.assertIsNone(observe_exit(model, profile, state, BASE))
    model.laneLines = []
    self.assertIsNone(observe_exit(model, profile, state, BASE))

  def test_signal_and_geometry_must_both_confirm(self):
    for conditions in ({'signal': False}, {'credible': False}, {'shift': 0.}, {'opening': 0.}, {'changing': True},
                       {'widening': True, 'shift': 0.}, {'reliable': False}):
      p = ExitPreview()
      for n in range(20):
        self.assertIsNone(p.limit(evidence(n, **conditions), 33.))
    p = ExitPreview()
    for n in range(4):
      self.assertIsNone(p.limit(evidence(n), 33.))
    self.assertIsNone(p.limit(evidence(3), 33.))
    self.assertIsNone(p.limit(evidence(4, reliable=False), 33.))
    self.assertAlmostEqual(p.limit(evidence(5), 33.), 32.3)
    self.assertIsNone(p.limit(evidence(10), 33.))
    self.assertIsNone(p.limit(evidence(11), 20.))

  def test_recent_signaled_crossing_requires_opening_then_closing(self):
    for opening, expected in ((.9, None), (1.4, 32.3)):
      p = ExitPreview()
      for n in range(10):
        self.assertIsNone(p.limit(evidence(n, changing=True, opening=opening), 33.))
      for n in range(10, 15):
        limit = p.limit(evidence(n, signal=False, opening=.5, shift=0., widening=True), 33.)
      self.assertEqual(limit, expected)

  def test_signal_cannot_sustain_a_moving_ceiling_indefinitely(self):
    p = ExitPreview()
    for n in range(100):
      limit = p.limit(evidence(n, drop=20.), 33.)
      self.assertEqual(limit, 32. if 4 <= n < 44 else None)

  def test_camera_clock_override_and_no_nominal_windup(self):
    rt = runtime()
    for n in range(5):
      result = rt.step(frame(n))
      rt.confirm_applied(frame(n).now_ns, applied=result.ceiling_mps is not None)
    self.assertEqual(result.reason, 'exit_preview')
    self.assertAlmostEqual(result.ceiling_mps, 32.3)
    self.assertTrue(rt.was_controlling)
    self.assertFalse(rt.last_cap)
    self.assertGreater(rt.filter.target, result.ceiling_mps)
    t = frame(5).now_ns
    event = DriverEvent('wheel', 1, t, 'curveAccelPress', 'accel', t)
    self.assertIsNone(rt.step(frame(5), event=event).ceiling_mps)
    for n in range(6, 20):
      self.assertIsNone(rt.step(frame(n)).ceiling_mps)

  def test_repeat_cannot_reissue_preview_or_keep_a_cap_after_braking(self):
    for preview in (True, False):
      with self.subTest(preview=preview):
        rt = runtime()
        for n in range(10):
          item = frame(n)
          if not preview:
            item = replace(item, profile=CurveProfile((.015,), (0.,), item.model_ns), exit_evidence=None)
          result = rt.step(item)
          rt.confirm_applied(item.now_ns, applied=result.ceiling_mps is not None)
        self.assertIsNotNone(result.ceiling_mps)
        self.assertEqual(result.reason, 'exit_preview' if preview else 'available')
        repeat = replace(item, now_ns=item.now_ns + STEP, brake_pressed=not preview)
        self.assertIsNone(rt.step(repeat).ceiling_mps)

  def test_suppression_and_immediate_release(self):
    for changes in ({'inputs_fresh': False}, {'drive_id': 2}, {'long_active': False}, {'gas_pressed': True},
                    {'brake_pressed': True}, {'tracking_lead': True}, {'tracking_lead': None}, {'following_lead': True},
                    {'following_lead': None}, {'steer_saturated': True}, {'force_decel': True}, {'camera_offset_ns': 0},
                    {'camera_offset_ns': OFFSET + 200_000_000}, {'exit_evidence': None}, {'cruise_mps': 30.}):
      with self.subTest(changes=changes):
        rt = runtime()
        for n in range(5):
          result = rt.step(frame(n))
        self.assertIsNotNone(result.ceiling_mps)
        self.assertIsNone(rt.step(replace(frame(5), **changes)).ceiling_mps)
