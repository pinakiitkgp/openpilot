import math
from types import SimpleNamespace
import unittest
from openpilot.starpilot.curve_speed.learning import LearnedCurve
from openpilot.starpilot.curve_speed.target import CurveProfile, Envelope, TargetFilter, clamp_floor, evaluate


class TestTarget(unittest.TestCase):
  def test_full_profile_selects_binding_apex_and_distance(self):
    result = evaluate(CurveProfile((0.0, 0.02, 0.01), (0.0, 150.0, 200.0), 100), LearnedCurve(), 30.0)
    assert result.binding_distance_m == 150
    self.assertAlmostEqual(result.speed_mps, math.sqrt((25 * 0.44704) ** 2 + 0.6 * 150))
    assert evaluate(CurveProfile((0.02,), (2000.0,), 100), LearnedCurve(), 30.0) == Envelope(30.0, 0.0)

  def test_farfield_correction_and_weather_only_lower_envelope(self):
    curve = LearnedCurve()
    profile = CurveProfile((0.004,), (30.0,), 100)
    corrected = evaluate(profile, curve, 35.0)
    expected = math.sqrt(curve.comfort(0.004 * 1.23) / (0.004 * 1.23) + 0.6 * 30)
    self.assertAlmostEqual(corrected.speed_mps, expected)
    assert evaluate(profile, curve, 35.0, weather_reduction=0.3).speed_mps < corrected.speed_mps
    assert evaluate(CurveProfile((-0.004,), (30.0,), 100), curve, 35.0) == corrected

  def test_floor_raises_apex_where_comfort_is_below_it(self):
    curve = LearnedCurve()
    kappa = 0.002
    self.assertLess(curve.comfort(kappa), 2.0)
    profile = CurveProfile((kappa,), (0.0,), 100)
    self.assertAlmostEqual(evaluate(profile, curve, 40.0, comfort_floor=2.0).speed_mps, math.sqrt(2.0 / kappa))
    self.assertGreater(evaluate(profile, curve, 40.0, comfort_floor=2.0).speed_mps, evaluate(profile, curve, 40.0).speed_mps)
    # Where comfort already exceeds the floor, the floor changes nothing; the learned maximum still caps the result.
    flat = CurveProfile((0.004,), (30.0,), 100)
    self.assertEqual(evaluate(flat, curve, 35.0, comfort_floor=1.5), evaluate(flat, curve, 35.0))

  def test_default_floor_changes_no_envelope(self):
    curve = LearnedCurve()
    for kappa in (0.0005, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1):
      for distance in (0.0, 40.0, 150.0):
        profile = CurveProfile((kappa,), (distance,), 100)
        self.assertEqual(evaluate(profile, curve, 30.0), evaluate(profile, curve, 30.0, comfort_floor=1.2))
        self.assertEqual(evaluate(profile, curve, 30.0), evaluate(profile, curve, 30.0, comfort_floor=None))

  def test_floor_is_clamped_and_never_exceeds_the_comfort_ceiling(self):
    self.assertEqual(clamp_floor(0.5), 1.2)
    self.assertEqual(clamp_floor(9), 2.5)
    self.assertEqual(clamp_floor('abc'), 1.2)
    self.assertEqual(clamp_floor(None), 1.2)
    self.assertEqual(clamp_floor(math.nan), 1.2)
    self.assertEqual(clamp_floor(math.inf), 1.2)
    self.assertEqual(clamp_floor('1.8'), 1.8)
    profile = CurveProfile((0.03,), (0.0,), 100)
    self.assertEqual(evaluate(profile, LearnedCurve(), 30.0, comfort_floor=9), evaluate(profile, LearnedCurve(), 30.0, comfort_floor=2.5))

  def test_floor_and_upstream_correction_at_thresholds(self):
    curve = LearnedCurve()
    saved = curve.document()
    for k, distance, scale in ((0.00399, 30., 1.), (0.004, 29.99, 1.), (0.004, 30., 1.23), (-0.004, 30., 1.23)):
      with self.subTest(k=k, distance=distance):
        profile = CurveProfile((k,), (distance,), 100)
        planned = evaluate(profile, curve, 40., comfort_floor=2.4, weather_reduction=0.1)
        self.assertAlmostEqual(planned.speed_mps, math.sqrt(2.4 * 0.9 / (abs(k) * scale) + 0.6 * distance))
        self.assertEqual(planned.binding_distance_m, distance)
    self.assertEqual(curve.document(), saved)
    self.assertFalse(curve.dirty)

  def test_invalid_profile_rejected_before_arithmetic(self):
    for curvatures, distances in [
      ((), ()),
      ((0.1,), ()),
      ((math.nan,), (0.0,)),
      ((0.1,), (-1.0,)),
      ((0.1,), (math.inf,)),
      ((0.1, 0.2), (1.0, 0.0)),
      ((0.1,) * 130, (0.0,) * 130),
    ]:
      with self.subTest(curvatures=curvatures, distances=distances):
        with self.assertRaises(ValueError):
          CurveProfile(curvatures, distances, 100)

  def test_model_extraction_checks_whole_profile_and_low_speed(self):
    model = SimpleNamespace(
      orientationRate=SimpleNamespace(z=[0.3, -0.3, 0.3]), velocity=SimpleNamespace(x=[0.0, 10.0, 2.99]), position=SimpleNamespace(x=[0.0, 10.0, 20.0])
    )
    profile = CurveProfile.from_model(model, 100)
    assert profile == CurveProfile((0.0, 0.03, 0.0), (0.0, 10.0, 20.0), 100)
    model.velocity.x[1] = math.inf
    assert CurveProfile.from_model(model, 100) is None

  def test_seed_rate_limits_and_exit_recovery(self):
    target = TargetFilter()
    previous = 32.0
    for _ in range(150):
      current = target.step(Envelope(15.0, 20.0), ego_mps=30.0, cruise_mps=35.0, dt=0.05)
      assert 0 <= previous - current <= 2.5 * 0.05 + 1e-12
      previous = current
    assert current < 15.1
    released = target.step(Envelope(35.0, 0.0), ego_mps=15.0, cruise_mps=35.0, dt=0.05)
    self.assertAlmostEqual(released - current, 3.0 * 0.05)

  def test_model_origin_roundoff_is_normalized_without_relaxing_future_geometry(self):
    model = SimpleNamespace(orientationRate=SimpleNamespace(z=[0.1, 0.2, 0.3]),
                            velocity=SimpleNamespace(x=[10.0, 10.0, 10.0]),
                            position=SimpleNamespace(x=[-6.64888977208733e-11, 10.0, 20.0]))
    profile = CurveProfile.from_model(model, 100)
    assert profile is not None
    self.assertEqual(profile.distances, (0.0, 10.0, 20.0))
    self.assertLess(model.position.x[0], 0.0)
    for distances in ([-1.0001e-6, 10.0, 20.0], [0.0, -1e-11, 20.0], [-1e-11, 10.0, 9.0]):
      with self.subTest(distances=distances):
        model.position.x = distances
        self.assertIsNone(CurveProfile.from_model(model, 100))

  def test_model_extraction_uses_2d_arc_length_for_cloverleaf_loops(self):
    # Path curving >90 deg (like a cloverleaf loop): car-frame x bends back while y keeps advancing.
    radius = 65.0
    angles = [math.radians(a) for a in range(0, 130, 10)]
    xs = [radius * math.sin(a) for a in angles]
    ys = [radius * (1.0 - math.cos(a)) for a in angles]
    self.assertLess(xs[-1], max(xs))  # confirms car-frame x reverses past 90 deg
    model = SimpleNamespace(
      orientationRate=SimpleNamespace(z=[15.0 / radius] * len(angles)),
      velocity=SimpleNamespace(x=[15.0] * len(angles)),
      position=SimpleNamespace(x=xs, y=ys),
    )
    profile = CurveProfile.from_model(model, 100)
    self.assertIsNotNone(profile)
    self.assertEqual(profile.distances[0], 0.0)
    self.assertTrue(all(b > a for a, b in zip(profile.distances, profile.distances[1:], strict=False)))
    # Arc length along 120 deg of R=65 m circle is ~136 m (chord sum slightly under).
    self.assertAlmostEqual(profile.distances[-1], radius * math.radians(120), delta=1.0)
    # Straight-line backwards geometry with y=0 must still be rejected.
    bad = SimpleNamespace(
      orientationRate=SimpleNamespace(z=[0.1, 0.1, 0.1]),
      velocity=SimpleNamespace(x=[10.0, 10.0, 10.0]),
      position=SimpleNamespace(x=[0.0, 10.0, 9.0], y=[0.0, 0.0, 0.0]),
    )
    self.assertIsNone(CurveProfile.from_model(bad, 100))

  def test_driver_reduction_is_immediate_ceiling_and_clock_gap_resets(self):
    target = TargetFilter()
    target.step(Envelope(35.0, 0.0), ego_mps=30.0, cruise_mps=35.0, dt=0.05)
    assert target.step(Envelope(15.0, 0.0), ego_mps=30.0, cruise_mps=15.0, dt=0.05) == 15.0
    with self.assertRaises(ValueError):
      target.step(Envelope(15.0, 0.0), ego_mps=30.0, cruise_mps=35.0, dt=1.0)
    assert target.target is None

  def test_unknown_weather_cannot_enter_envelope(self):
    for weather in [-0.1, 1.1, math.nan, True]:
      with self.subTest(weather=weather):
        with self.assertRaises(ValueError):
          evaluate(CurveProfile((0.01,), (0.0,), 100), LearnedCurve(), 30.0, weather_reduction=weather)
