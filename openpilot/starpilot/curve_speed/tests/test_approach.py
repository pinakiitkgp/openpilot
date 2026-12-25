import math
import unittest
from dataclasses import replace
from types import SimpleNamespace as NS

from openpilot.starpilot.curve_speed.approach import Bend, BendApproach, detect_bend
from openpilot.starpilot.curve_speed.runtime import Frame, Runtime
from openpilot.starpilot.curve_speed.target import CurveProfile, Envelope, TargetFilter

START = 10_000_000_000
STEP = 50_000_000


def observation(n=1, *, radius=70., count=9, step=8., direction=1, path_direction=None, change='off'):
  sign = direction if path_direction is None else path_direction
  angles = [i * step / radius for i in range(count)]
  model = NS(meta=NS(laneChangeState=change), frameId=n, timestampEof=START + n * STEP,
             position=NS(x=[0.] + [80. + radius * math.sin(a) for a in angles],
                         y=[0.] + [sign * radius * (1 - math.cos(a)) for a in angles]),
             velocity=NS(x=[25.] * (count + 1)), orientationRate=NS(z=[0.] + [direction * 25. / radius] * count))
  profile = CurveProfile.from_model(model, model.timestampEof + STEP)
  return model, profile


def car(right=True, left=False):
  return NS(rightBlinker=right, leftBlinker=left)


def bend(n):
  return Bend(1, 80., 150., .5, START + n * STEP, n)


def sample(n):
  now = START + (n + 1) * STEP
  profile = CurveProfile((0., .015, .015, .015, .015), (0., 80., 90., 100., 110.), now)
  return Frame(now, now, True, profile, True, True, True, False, 33., 26., 0., False, True, False, False,
               drive_id=1, following_lead=False, bend=bend(n))


class TestBendGeometry(unittest.TestCase):
  def test_matching_arc_in_either_direction_and_without_indicator(self):
    for direction in (1, -1):
      md, profile = observation(direction=direction)
      for state in (car(direction == 1, direction == -1), car(False)):
        result = detect_bend(md, profile, state, .5)
        self.assertEqual(result.direction, direction)
        self.assertAlmostEqual(result.start_m, 80.)
        self.assertAlmostEqual(result.end_m, 144., delta=.1)

  def test_moderate_short_inconsistent_and_lane_change_paths(self):
    for args in ({'radius': 450.}, {'count': 3}, {'step': 2.}, {'path_direction': -1},
                 {'path_direction': 0}, {'change': 'preLaneChange'}, {'change': 'laneChangeStarting'}):
      with self.subTest(args=args):
        self.assertIsNone(detect_bend(*observation(**args), car(), .5))

  def test_ambiguous_signals_and_invalid_data(self):
    md, profile = observation()
    for state in (car(False, True), car(True, True)):
      self.assertIsNone(detect_bend(md, profile, state, .5))
    for delay in (None, -.1, 1.2, float('nan')):
      self.assertIsNone(detect_bend(md, profile, car(), delay))
    md.orientationRate.z[4] *= -1
    self.assertIsNone(detect_bend(md, profile, car(), .5))
    md.orientationRate.z[4] = 0.
    self.assertIsNone(detect_bend(md, CurveProfile.from_model(md, START), car(), .5))
    md.position.y.pop()
    self.assertIsNone(detect_bend(md, profile, car(), .5))

  def test_missing_camera_information_and_zero_length_chord(self):
    md, profile = observation()
    md.frameId = None
    self.assertIsNone(detect_bend(md, profile, car(), .5))
    md, profile = observation()
    md.position.x[4], md.position.y[4] = md.position.x[3], md.position.y[3]
    self.assertIsNone(detect_bend(md, CurveProfile.from_model(md, START), car(), .5))


class TestBendApproach(unittest.TestCase):
  def test_needs_distinct_consistent_recent_camera_observations(self):
    env = Envelope(19., 110.)
    for change in ({'frame_id': 3}, {'camera_ns': bend(2).camera_ns}, {'camera_ns': bend(3).camera_ns + 120_000_000},
                   {'direction': -1}, {'start_m': 111.}, {'end_m': 109.}):
      with self.subTest(change=change):
        policy = BendApproach(1.8)
        for n in (1, 2, 3):
          self.assertIsNone(policy.limit(bend(n), env, 27.))
        self.assertIsNone(policy.limit(replace(bend(4), **change), env, 27.))
        self.assertIsNone(policy.limit(bend(5), env, 27.))

  def test_distance_delay_and_raw_limit(self):
    def check(delay, speed, distance, raw):
      policy = BendApproach(1.8)
      for n in range(1, 5):
        result = policy.limit(replace(bend(n), start_m=0., delay_s=delay), Envelope(raw, distance), speed)
      return result

    self.assertEqual(check(.5, 25., 10., 14.), 23.2)
    self.assertEqual(check(.5, 25., 10., 24.), 24.)
    self.assertIsNone(check(.5, 14., 10., 12.))
    self.assertIsNone(check(.5, 25., 80., 26.))
    self.assertLess(check(.5, 25., 120., 18.), check(0., 25., 120., 18.))
    self.assertLess(check(.5, 25., 120., 18.), check(.5, 25., 150., 18.))
    normal = TargetFilter()
    nominal = normal.step(Envelope(18., 150.), ego_mps=25., cruise_mps=33., dt=.05)
    normal.tighten(check(0., 25., 150., 18.))
    self.assertEqual(normal.target, nominal)
    normal.tighten(check(.5, 25., 10., 14.))
    self.assertEqual(normal.target, 23.2)
    normal.tighten(24.)
    self.assertEqual(normal.target, 23.2)
    self.assertLessEqual(normal.step(Envelope(33., 0.), ego_mps=25., cruise_mps=33., dt=.05), 23.35)

  def test_catches_up_with_slowing_traffic_only_after_confirmation(self):
    stock, adaptive = Runtime(enabled=True), Runtime(enabled=True)
    stock.entry_lateral_accel = adaptive.entry_lateral_accel = 2.8
    adaptive.approach = BendApproach(1.8)
    for n in range(1, 7):
      frame = replace(sample(n), tracking_lead=True, following_lead=True)
      base, trial = stock.step(frame), adaptive.step(frame)
      if n < 6:
        self.assertEqual(base, trial)
    self.assertGreater(base.ceiling_mps, frame.ego_mps)
    self.assertEqual(trial.ceiling_mps, frame.ego_mps - 1.8)
    self.assertGreaterEqual(trial.ceiling_mps, trial.candidate_mps)
    released = adaptive.step(replace(sample(7), bend=None))
    self.assertLessEqual(released.ceiling_mps, trial.ceiling_mps + .15)

  def test_moderate_freeway_curves_at_75_mph(self):
    # At 75 mph the existing 2.8 m/s² entry gate lies between 400 and 405 m.
    for radius in (350., 400., 405., 450., 550., 700., 1000.):
      for direction in (1, -1):
        stock, runtime = Runtime(enabled=True), Runtime(enabled=True)
        stock.entry_lateral_accel = runtime.entry_lateral_accel = 2.8
        runtime.approach = BendApproach(1.8)
        capped = False
        for n in range(1, 61):
          md, profile = observation(n, radius=radius, direction=direction, count=25)
          frame = replace(sample(n), blinker=False, ego_mps=75 * .44704, cruise_mps=75 * .44704,
                          profile=profile, bend=detect_bend(md, profile, car(False), .5))
          result = runtime.step(frame)
          self.assertEqual(result, stock.step(frame))
          self.assertEqual(runtime.approach.count, 0)
          capped |= result.ceiling_mps is not None
        self.assertEqual(capped, radius <= 400.)

  def test_authority_loss_invalidates_evidence_and_blocks_reuse(self):
    for change in ({'inputs_fresh': False}, {'enabled': False}, {'long_active': False}, {'system_longitudinal': False},
                   {'force_decel': True}, {'brake_pressed': True}, {'gas_pressed': True}, {'following_lead': True},
                   {'following_lead': None}, {'drive_id': 2}, {'ego_mps': float('nan')}):
      with self.subTest(change=change):
        runtime = Runtime(enabled=True, no_lead=True)
        runtime.entry_lateral_accel = 2.8
        runtime.approach = BendApproach(1.8)
        for n in range(1, 10):
          runtime.step(sample(n))
        self.assertEqual(runtime.approach.count, 4)
        result = runtime.step(replace(sample(10), **change))
        if 'drive_id' not in change:
          self.assertIsNone(result.ceiling_mps)
        self.assertEqual(runtime.approach.count, 0)

  def test_stale_future_or_absent_camera_requires_reconfirmation(self):
    for bad in (None, bend(1), bend(13)):
      runtime = Runtime(enabled=True)
      runtime.approach = BendApproach(1.8)
      for n in range(1, 8):
        runtime.step(sample(n))
      runtime.step(replace(sample(8), bend=bad))
      self.assertEqual(runtime.approach.count, 0)
      runtime.step(sample(9))
      self.assertEqual(runtime.approach.count, 1)

  def test_repeated_snapshot_does_not_republish_preview_on_override(self):
    runtime = Runtime(enabled=True)
    runtime.entry_lateral_accel = 2.8
    runtime.approach = BendApproach(1.8)
    for n in range(1, 10):
      result = runtime.step(sample(n))
    self.assertIsNotNone(result.ceiling_mps)
    item = sample(9)
    self.assertIsNone(runtime.step(replace(item, now_ns=item.now_ns + STEP, brake_pressed=True)).ceiling_mps)
