"""Unit tests for stock-planner CurveBrakingAssist and its PBM preferences."""

import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from openpilot.cereal import log, messaging
from opendbc.car import structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.longitudinal.curve_braking_assist import (
  CurveBrakingAssist,
  _extract_geometry,
)
from openpilot.starpilot.longitudinal.curve_braking_assist_preferences import (
  COMFORT_DEFAULT,
  COMFORT_KEY,
  COMFORT_MAX,
  COMFORT_MIN,
  CurveBrakingAssistPreferences,
  KEY,
  clamp_comfort,
)
from openpilot.starpilot.longitudinal.upstream.planner import LongitudinalPlanner
from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import FeaturePage, FeatureSettingsRequest


def _crv_cp():
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CRV_5G)
  cp.openpilotLongitudinalControl = True
  return cp.as_reader()


def _write_pref(params: Params, key: str, raw: bytes) -> None:
  prefs = CurveBrakingAssistPreferences(params)
  path = Path(prefs.get_param_path(key))
  expected = path.read_bytes() if path.exists() else None
  res = commit_exact(prefs, key=key, max_bytes=16, raw=raw, expected=expected,
                     authorized=lambda: True, temp_prefix=".test-cba-", lock_root=prefs.root)
  assert res.verified


def _make_sm(*, v_ego: float = 30.0, v_cruise_kph: float = 120.0, yaw_rate: float = 0.0,
             e2e_accel: float = 0.0, experimental: bool = True, enabled: bool = True,
             long_active: bool = True, gas: bool = False, brake: bool = False,
             force_decel: bool = False, pos_x=None, pos_y=None, vel_x=None, ori_z=None):
  svcs = ['carControl', 'carState', 'controlsState', 'selfdriveState', 'radarState', 'modelV2', 'vehicleParameters']
  sm = messaging.SubMaster(svcs)
  for s in svcs:
    sm.updated[s] = True
    sm.valid[s] = True
    sm.alive[s] = True
    sm.logMonoTime[s] = 10_000_000_000

  cc = structs.CarControl.new_message()
  cc.longActive = long_active
  cc.orientationNED = [0.0, 0.0, 0.0]
  sm.data['carControl'] = cc.as_reader()

  cs = structs.CarState.new_message()
  cs.vEgo = v_ego
  cs.aEgo = 0.0
  cs.canValid = True
  cs.canTimeout = False
  cs.vCruise = v_cruise_kph
  cs.gasPressed = gas
  cs.brakePressed = brake
  cs.standstill = v_ego < 0.1
  cs.cruiseState.enabled = enabled
  cs.cruiseState.speed = v_cruise_kph / 3.6
  sm.data['carState'] = cs.as_reader()

  ctrl = log.ControlsState.new_message()
  ctrl.longControlState = LongCtrlState.pid
  ctrl.forceDecel = force_decel
  sm.data['controlsState'] = ctrl.as_reader()

  sd = log.SelfdriveState.new_message()
  sd.enabled = enabled
  sd.experimentalMode = experimental
  sd.personality = log.LongitudinalPersonality.standard
  sm.data['selfdriveState'] = sd.as_reader()

  sm.data['radarState'] = log.RadarState.new_message().as_reader()

  t_idxs = list(ModelConstants.T_IDXS)
  md = log.ModelDataV2.new_message()
  md.position.t = t_idxs
  md.position.x = [v_ego * t for t in t_idxs] if pos_x is None else list(pos_x)
  md.position.y = [0.0] * len(t_idxs) if pos_y is None else list(pos_y)
  md.position.z = [0.0] * len(t_idxs)
  md.velocity.t = t_idxs
  md.velocity.x = [v_ego] * len(t_idxs) if vel_x is None else list(vel_x)
  md.velocity.y = [0.0] * len(t_idxs)
  md.velocity.z = [0.0] * len(t_idxs)
  md.acceleration.t = t_idxs
  md.acceleration.x = [e2e_accel] * len(t_idxs)
  md.acceleration.y = [0.0] * len(t_idxs)
  md.acceleration.z = [0.0] * len(t_idxs)
  md.orientationRate.t = t_idxs
  md.orientationRate.z = ([yaw_rate if t >= 2.0 else 0.0 for t in t_idxs] if ori_z is None else list(ori_z))
  md.action.desiredAcceleration = e2e_accel
  sm.data['modelV2'] = md.as_reader()
  return sm


def _make_cba(params: Params, enabled: bool = True, comfort: float = COMFORT_DEFAULT) -> CurveBrakingAssist:
  _write_pref(params, KEY, b"1" if enabled else b"0")
  _write_pref(params, COMFORT_KEY, f"{comfort:.1f}".encode())
  return CurveBrakingAssist(params=params)


class TestCurveBrakingAssistPreferences(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.params = Params(self.tmp.name)

  def test_defaults_and_round_trip(self):
    prefs = CurveBrakingAssistPreferences(self.params)
    self.assertFalse(prefs.enabled())
    self.assertEqual(prefs.comfort(), COMFORT_DEFAULT)

    _write_pref(self.params, KEY, b"1")
    _write_pref(self.params, COMFORT_KEY, b"2.8")
    self.assertTrue(prefs.enabled())
    self.assertAlmostEqual(prefs.comfort(), 2.8)
    # Stored outside the native params directory so clearAll won't sweep them.
    self.assertNotEqual(Path(prefs.get_param_path(KEY)).parent, Path(self.params.get_param_path("SetSpeedAssist")).parent)

  def test_clamping_and_invalid_values(self):
    self.assertEqual(clamp_comfort(0.1), COMFORT_MIN)
    self.assertEqual(clamp_comfort(9.9), COMFORT_MAX)
    self.assertEqual(clamp_comfort("bad"), COMFORT_DEFAULT)
    self.assertEqual(clamp_comfort(math.nan), COMFORT_DEFAULT)
    self.assertEqual(clamp_comfort(math.inf), COMFORT_DEFAULT)

    prefs = CurveBrakingAssistPreferences(self.params)
    _write_pref(self.params, COMFORT_KEY, b"9.0")
    self.assertEqual(prefs.comfort(), COMFORT_MAX)
    _write_pref(self.params, COMFORT_KEY, b"0.5")
    self.assertEqual(prefs.comfort(), COMFORT_MIN)
    _write_pref(self.params, COMFORT_KEY, b"garbage")
    self.assertEqual(prefs.comfort(), COMFORT_DEFAULT)


class TestCurveBrakingAssistGeometry(unittest.TestCase):
  def test_cloverleaf_2d_arc_length_stays_monotonic(self):
    radius = 65.0
    angles = [math.radians(a) for a in range(0, 130, 10)]
    xs = [radius * math.sin(a) for a in angles]
    ys = [radius * (1.0 - math.cos(a)) for a in angles]
    self.assertLess(xs[-1], max(xs))
    model = SimpleNamespace(
      position=SimpleNamespace(x=xs, y=ys),
      velocity=SimpleNamespace(x=[15.0] * len(angles)),
      orientationRate=SimpleNamespace(z=[15.0 / radius] * len(angles)),
    )
    geom = _extract_geometry(model)
    self.assertIsNotNone(geom)
    arc, curvs, _ = geom
    self.assertEqual(arc[0], 0.0)
    self.assertTrue(all(b > a for a, b in zip(arc, arc[1:], strict=False)))
    self.assertAlmostEqual(arc[-1], radius * math.radians(120), delta=1.0)
    self.assertTrue(all(abs(k - 1.0 / radius) < 1e-6 for k in curvs))

  def test_reversal_and_negative_origin_rejected_but_roundoff_allowed(self):
    bad = SimpleNamespace(
      position=SimpleNamespace(x=[0.0, 10.0, 9.0], y=[0.0, 0.0, 0.0]),
      velocity=SimpleNamespace(x=[10.0, 10.0, 10.0]),
      orientationRate=SimpleNamespace(z=[0.1, 0.1, 0.1]),
    )
    self.assertIsNone(_extract_geometry(bad))

    neg = SimpleNamespace(
      position=SimpleNamespace(x=[-0.1, 10.0, 20.0], y=[0.0, 0.0, 0.0]),
      velocity=SimpleNamespace(x=[10.0, 10.0, 10.0]),
      orientationRate=SimpleNamespace(z=[0.0, 0.0, 0.0]),
    )
    self.assertIsNone(_extract_geometry(neg))

    tiny = SimpleNamespace(
      position=SimpleNamespace(x=[-5e-11, 10.0, 20.0], y=[0.0, 0.0, 0.0]),
      velocity=SimpleNamespace(x=[10.0, 10.0, 10.0]),
      orientationRate=SimpleNamespace(z=[0.0, 0.0, 0.0]),
    )
    geom = _extract_geometry(tiny)
    self.assertIsNotNone(geom)
    self.assertEqual(geom[0][0], 0.0)


class TestCurveBrakingAssistControl(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.params = Params(self.tmp.name)

  def test_freeway_bend_stays_inactive_and_matches_stock(self):
    # Moderate freeway bend at 75 mph: R ~ 550 m (k=0.00182 -> lat ~ 2.04 m/s^2 < 2.8, k < 0.003).
    sm = _make_sm(v_ego=33.5, v_cruise_kph=120.6, yaw_rate=0.061, e2e_accel=-0.1)
    cba = _make_cba(self.params, enabled=True, comfort=2.0)
    for _ in range(30):
      out, active = cba.update(sm, a_e2e=-0.1, a_prev=-0.1, v_cruise=33.5, reset_state=False)
      self.assertFalse(active)
      self.assertEqual(out, -0.1)

    # Full planner comparison: bit-identical when off or on mild freeway bend.
    cp = _crv_cp()
    stock = LongitudinalPlanner(cp)
    with_cba = LongitudinalPlanner(cp)
    with_cba.curve_braking_assist = _make_cba(self.params, enabled=True, comfort=2.0)
    for _ in range(20):
      stock.update(sm, now_ns=10_000_000_000)
      with_cba.update(sm, now_ns=10_000_000_000)
      self.assertFalse(with_cba.curve_braking_assist_active)
      self.assertEqual(stock.output_a_target, with_cba.output_a_target)

  def test_spike_filter_requires_three_of_five_frames(self):
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    sharp = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0)
    straight = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.0, e2e_accel=0.0)

    # Two sharp frames only -> rejected.
    for _ in range(2):
      _, active = cba.update(sharp, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False)
      self.assertFalse(active)
    for _ in range(3):
      _, active = cba.update(straight, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False)
      self.assertFalse(active)

    # Three sharp frames -> engages.
    for _ in range(3):
      out, active = cba.update(sharp, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False)
    self.assertTrue(active)
    self.assertLess(out, 0.0)

  def test_uncapped_braking_exceeds_1p8_and_never_weakens_model(self):
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    # Tight curve 60 m ahead at 30 m/s (yaw_rate=0.45 -> R=66.7 m, v_lat=12.9 m/s) requires strong braking!
    t_idxs = list(ModelConstants.T_IDXS)
    pos_x = [30.0 * t for t in t_idxs]
    ori_z = [0.45 if 2.0 <= t <= 3.0 else 0.0 for t in t_idxs]
    sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=-0.5, pos_x=pos_x, ori_z=ori_z)

    min_out = 0.0
    for _ in range(60):
      out, active = cba.update(sm, a_e2e=-0.5, a_prev=min_out, v_cruise=33.3, reset_state=False)
      min_out = min(min_out, out)
    self.assertTrue(active)
    self.assertLess(min_out, -2.0)  # no artificial -1.8 m/s^2 cap

    # Stronger model braking always wins.
    out, active = cba.update(sm, a_e2e=-3.5, a_prev=-3.5, v_cruise=33.3, reset_state=False)
    self.assertEqual(out, -3.5)
    self.assertFalse(active)

  def test_inhibits_on_override_and_chill_mode_and_comfort_scales_braking(self):
    t_idxs = list(ModelConstants.T_IDXS)
    pos_x = [30.0 * t for t in t_idxs]
    ori_z = [0.12 if t >= 3.0 else 0.0 for t in t_idxs]
    sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=0.0, pos_x=pos_x, ori_z=ori_z)

    with tempfile.TemporaryDirectory() as d_soft, tempfile.TemporaryDirectory() as d_firm:
      cba_soft = _make_cba(Params(d_soft), enabled=True, comfort=1.8)
      cba_firm = _make_cba(Params(d_firm), enabled=True, comfort=3.0)
      for _ in range(50):
        out_soft, _ = cba_soft.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False)
        out_firm, _ = cba_firm.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False)
      self.assertLess(out_soft, out_firm)

      # Gas, brake, and Chill mode reset immediately.
      for kw in (dict(gas=True), dict(brake=True), dict(experimental=False), dict(force_decel=True)):
        sm_bad = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=0.0, pos_x=pos_x, ori_z=ori_z, **kw)
        out, active = cba_soft.update(sm_bad, a_e2e=0.0, a_prev=-1.0, v_cruise=33.3, reset_state=False)
        self.assertFalse(active)
        self.assertEqual(out, 0.0)

  def test_set_speed_assist_and_accel_boost_inhibited_while_curve_braking(self):
    self.params.put_bool("SetSpeedAssist", True, block=True)
    cp = _crv_cp()
    planner = LongitudinalPlanner(cp)
    planner.curve_braking_assist = _make_cba(self.params, enabled=True, comfort=2.5)
    t_idxs = list(ModelConstants.T_IDXS)
    sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=0.0,
                  pos_x=[30.0 * t for t in t_idxs],
                  ori_z=[0.40 if t >= 2.0 else 0.0 for t in t_idxs])
    for _ in range(30):
      planner.update(sm, now_ns=10_000_000_000)
    self.assertTrue(planner.curve_braking_assist_active)
    self.assertEqual(planner.accel_boost_added, 0.0)
    self.assertLess(planner.output_a_target, -0.5)


class TestCurveBrakingAssistSettings(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    self.params = Params(self.tmp.name)
    self.owner = FeatureSettingsOwner(
      self.params, lambda _scope: True,
      vehicle_fingerprint=lambda: "HONDA_CRV_5G",
      vehicle_params=_crv_cp,
      galaxy=lambda: True,
    )

  def test_settings_stock_only_gating_and_apply(self):
    def snap():
      return {r.key: r for r in self.owner.snapshot(
        FeaturePage.PROFILES, parked=True, system_long=True, lateral_context=None, metric=False).rows}

    # Default planner is StarPilot -> stock-only CurveBrakingAssist / CurveComfort are grayed out & refuse writes.
    self.params.put_bool("UseStarPilotLongitudinalPlanner", True, block=True)
    snap_sp = snap()
    self.assertFalse(snap_sp[KEY].available)
    self.assertFalse(snap_sp[COMFORT_KEY].available)
    self.assertFalse(self.owner.apply(FeatureSettingsRequest(KEY, None, "On")))
    self.assertFalse(self.owner.apply(FeatureSettingsRequest(COMFORT_KEY, None, "2.2")))

    # Switch to stock planner -> available and writable.
    self.params.put_bool("UseStarPilotLongitudinalPlanner", False, block=True)
    s1 = snap()
    self.assertTrue(s1[KEY].available)
    self.assertEqual(s1[KEY].value, "Off")
    self.assertTrue(s1[COMFORT_KEY].available)
    self.assertEqual(s1[COMFORT_KEY].value, "2.5")

    self.assertTrue(self.owner.apply(FeatureSettingsRequest(KEY, None, "On")))
    self.assertTrue(self.owner.apply(FeatureSettingsRequest(COMFORT_KEY, None, "2.2")))
    self.assertFalse(self.owner.apply(FeatureSettingsRequest(COMFORT_KEY, b"2.2", "9.9")))

    s2 = snap()
    self.assertEqual(s2[KEY].value, "On")
    self.assertEqual(s2[COMFORT_KEY].value, "2.2")


if __name__ == '__main__':
  unittest.main()
