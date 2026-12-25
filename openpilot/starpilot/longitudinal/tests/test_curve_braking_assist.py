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
  STOCK_CURVE_SLOWDOWN_KEY,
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
             force_decel: bool = False, pos_x=None, pos_y=None, vel_x=None, ori_z=None,
             now_ns: int = 10_000_000_000, model_valid: bool = True, model_alive: bool = True):
  svcs = ['carControl', 'carState', 'controlsState', 'selfdriveState', 'radarState', 'modelV2', 'vehicleParameters']
  sm = messaging.SubMaster(svcs)
  for s in svcs:
    sm.updated[s] = True
    sm.valid[s] = model_valid if s == 'modelV2' else True
    sm.alive[s] = model_alive if s == 'modelV2' else True
    sm.logMonoTime[s] = now_ns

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


def _make_cba(params: Params, enabled: bool = True, comfort: float = COMFORT_DEFAULT,
              stock_slowdown: bool = True) -> CurveBrakingAssist:
  _write_pref(params, KEY, b"1" if enabled else b"0")
  _write_pref(params, COMFORT_KEY, f"{comfort:.1f}".encode())
  _write_pref(params, STOCK_CURVE_SLOWDOWN_KEY, b"1" if stock_slowdown else b"0")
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
    self.assertTrue(prefs.stock_curve_slowdown_enabled())

    _write_pref(self.params, KEY, b"1")
    _write_pref(self.params, COMFORT_KEY, b"2.8")
    _write_pref(self.params, STOCK_CURVE_SLOWDOWN_KEY, b"0")
    self.assertTrue(prefs.enabled())
    self.assertAlmostEqual(prefs.comfort(), 2.8)
    self.assertFalse(prefs.stock_curve_slowdown_enabled())
    # Stored outside the native params directory so clearAll won't sweep them.
    self.assertNotEqual(Path(prefs.get_param_path(KEY)).parent, Path(self.params.get_param_path("SetSpeedAssist")).parent)
    self.assertNotEqual(Path(prefs.get_param_path(STOCK_CURVE_SLOWDOWN_KEY)).parent,
                        Path(self.params.get_param_path("SetSpeedAssist")).parent)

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
    arc, curvs = geom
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
    cba = _make_cba(self.params, enabled=True, comfort=2.0)
    now = 10_000_000_000
    for _ in range(30):
      now += 50_000_000
      sm = _make_sm(v_ego=33.5, v_cruise_kph=120.6, yaw_rate=0.061, e2e_accel=-0.1, now_ns=now)
      out, active = cba.update(sm, a_e2e=-0.1, a_prev=-0.1, v_cruise=33.5, reset_state=False, now_ns=now)
      self.assertFalse(active)
      self.assertEqual(out, -0.1)

    # Full planner comparison: bit-identical when off or on mild freeway bend.
    cp = _crv_cp()
    stock = LongitudinalPlanner(cp)
    with_cba = LongitudinalPlanner(cp)
    with_cba.curve_braking_assist = _make_cba(self.params, enabled=True, comfort=2.0)
    for _ in range(20):
      now += 50_000_000
      sm = _make_sm(v_ego=33.5, v_cruise_kph=120.6, yaw_rate=0.061, e2e_accel=-0.1, now_ns=now)
      stock.update(sm, now_ns=now)
      with_cba.update(sm, now_ns=now)
      self.assertFalse(with_cba.curve_braking_assist_active)
      self.assertEqual(stock.output_a_target, with_cba.output_a_target)

  def test_spike_filter_requires_three_of_five_frames(self):
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    now = 10_000_000_000

    # Two sharp frames only -> rejected.
    for _ in range(2):
      now += 50_000_000
      sharp = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0, now_ns=now)
      _, active = cba.update(sharp, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
      self.assertFalse(active)
    for _ in range(3):
      now += 50_000_000
      straight = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.0, e2e_accel=0.0, now_ns=now)
      _, active = cba.update(straight, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
      self.assertFalse(active)

    # Three sharp frames -> engages.
    for _ in range(3):
      now += 50_000_000
      sharp = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0, now_ns=now)
      out, active = cba.update(sharp, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
    self.assertTrue(active)
    self.assertLess(out, 0.0)

  def test_uncapped_braking_exceeds_1p8_and_never_weakens_model(self):
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    # Tight curve 60 m ahead at 30 m/s (yaw_rate=0.45 -> R=66.7 m, v_lat=12.9 m/s) requires strong braking!
    t_idxs = list(ModelConstants.T_IDXS)
    pos_x = [30.0 * t for t in t_idxs]
    ori_z = [0.45 if 2.0 <= t <= 3.0 else 0.0 for t in t_idxs]

    min_out = 0.0
    now = 10_000_000_000
    for _ in range(60):
      now += 50_000_000
      sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=-0.5, pos_x=pos_x, ori_z=ori_z, now_ns=now)
      out, active = cba.update(sm, a_e2e=-0.5, a_prev=min_out, v_cruise=33.3, reset_state=False, now_ns=now)
      min_out = min(min_out, out)
    self.assertTrue(active)
    self.assertLess(min_out, -2.0)  # no artificial -1.8 m/s^2 cap

    # Stronger model braking always wins.
    now += 50_000_000
    sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=-3.5, pos_x=pos_x, ori_z=ori_z, now_ns=now)
    out, active = cba.update(sm, a_e2e=-3.5, a_prev=-3.5, v_cruise=33.3, reset_state=False, now_ns=now)
    self.assertEqual(out, -3.5)
    self.assertFalse(active)

  def test_inhibits_on_override_and_chill_mode_and_comfort_scales_braking(self):
    t_idxs = list(ModelConstants.T_IDXS)
    pos_x = [30.0 * t for t in t_idxs]
    ori_z = [0.12 if t >= 3.0 else 0.0 for t in t_idxs]

    with tempfile.TemporaryDirectory() as d_soft, tempfile.TemporaryDirectory() as d_firm:
      cba_soft = _make_cba(Params(d_soft), enabled=True, comfort=1.8)
      cba_firm = _make_cba(Params(d_firm), enabled=True, comfort=3.0)
      now = 10_000_000_000
      for _ in range(50):
        now += 50_000_000
        sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=0.0, pos_x=pos_x, ori_z=ori_z, now_ns=now)
        out_soft, _ = cba_soft.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
        out_firm, _ = cba_firm.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
      self.assertLess(out_soft, out_firm)

      # Gas, brake, and Chill mode reset immediately.
      for kw in (dict(gas=True), dict(brake=True), dict(experimental=False), dict(force_decel=True)):
        now += 50_000_000
        sm_bad = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=0.0, pos_x=pos_x, ori_z=ori_z, now_ns=now, **kw)
        out, active = cba_soft.update(sm_bad, a_e2e=0.0, a_prev=-1.0, v_cruise=33.3, reset_state=False, now_ns=now)
        self.assertFalse(active)
        self.assertEqual(out, 0.0)

  def test_set_speed_assist_and_accel_boost_inhibited_while_curve_braking(self):
    self.params.put_bool("SetSpeedAssist", True, block=True)
    cp = _crv_cp()
    planner = LongitudinalPlanner(cp)
    planner.curve_braking_assist = _make_cba(self.params, enabled=True, comfort=2.5)
    t_idxs = list(ModelConstants.T_IDXS)
    now = 10_000_000_000
    for _ in range(30):
      now += 50_000_000
      sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, e2e_accel=0.0,
                    pos_x=[30.0 * t for t in t_idxs],
                    ori_z=[0.40 if t >= 2.0 else 0.0 for t in t_idxs], now_ns=now)
      planner.update(sm, now_ns=now)
    self.assertTrue(planner.curve_braking_assist_active)
    self.assertEqual(planner.accel_boost_added, 0.0)
    self.assertLess(planner.output_a_target, -0.5)

  def test_acceleration_recovery_releases_inside_sustained_curve(self):
    # Enter a tight loop (R=65 m -> k=0.0154 -> v_lat=12.75 m/s at comfort=2.5).
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    t_idxs = list(ModelConstants.T_IDXS)
    now = 10_000_000_000
    for _ in range(10):
      now += 50_000_000
      fast = _make_sm(v_ego=25.0, v_cruise_kph=120.0, e2e_accel=-0.2,
                      pos_x=[25.0 * t for t in t_idxs],
                      ori_z=[0.0154 * 25.0 for _ in t_idxs], now_ns=now)
      _, active = cba.update(fast, a_e2e=-0.2, a_prev=-0.5, v_cruise=33.3, reset_state=False, now_ns=now)
    self.assertTrue(active)
    self.assertTrue(cba.curve_sustained)

    # Now inside the same sustained loop, speed is already below v_lat (10 m/s < 12.75 m/s)
    # and the model requests +0.4 m/s^2 acceleration: assist must ramp up and release cleanly!
    for _ in range(40):
      now += 50_000_000
      slow = _make_sm(v_ego=10.0, v_cruise_kph=120.0, e2e_accel=0.4,
                      pos_x=[10.0 * t for t in t_idxs],
                      ori_z=[0.0154 * 10.0 for _ in t_idxs], now_ns=now)
      out, active = cba.update(slow, a_e2e=0.4, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
    self.assertTrue(cba.curve_sustained)
    self.assertFalse(active)
    self.assertAlmostEqual(out, 0.4)

  def test_stock_curve_slowdown_yields_to_cba_and_toggles_independently(self):
    t_idxs = list(ModelConstants.T_IDXS)
    # 1. With CBA On and StockCurveSlowdown On: once CBA owns sustained tight curve and speed < v_lat,
    # stock -0.5 m/s^2 must NOT drag down the +0.2 model accel, while AccelBoost stays inhibited.
    cp = _crv_cp()
    p_cba = LongitudinalPlanner(cp)
    p_cba.curve_braking_assist = _make_cba(self.params, enabled=True, comfort=2.5, stock_slowdown=True)
    now = 10_000_000_000
    for _ in range(25):
      now += 50_000_000
      sm_loop = _make_sm(v_ego=12.0, v_cruise_kph=120.0, e2e_accel=0.2,
                         pos_x=[12.0 * t for t in t_idxs],
                         vel_x=[14.0 for _ in t_idxs],
                         ori_z=[0.224 for _ in t_idxs], now_ns=now)
      p_cba.update(sm_loop, now_ns=now)
    self.assertTrue(p_cba.curve_braking_assist.curve_sustained)
    self.assertFalse(p_cba.curve_braking_assist_active)
    self.assertEqual(p_cba.accel_boost_added, 0.0)
    self.assertEqual(p_cba.curve_speed.accel_offset, 0.0)
    self.assertGreaterEqual(p_cba.output_a_target, 0.19)

    # Exiting straight to mild/straight road with +0.05 never dips negative from hidden stock offset.
    now += 50_000_000
    sm_exit = _make_sm(v_ego=12.0, v_cruise_kph=120.0, e2e_accel=0.05, now_ns=now)
    p_cba.update(sm_exit, now_ns=now)
    self.assertGreaterEqual(p_cba.output_a_target, 0.04)

    # 2. With CBA Off and StockCurveSlowdown On: native -0.5 m/s^2 slowdown runs.
    with tempfile.TemporaryDirectory() as d_on, tempfile.TemporaryDirectory() as d_off:
      p_on = LongitudinalPlanner(cp)
      p_on.curve_braking_assist = _make_cba(Params(d_on), enabled=False, stock_slowdown=True)
      p_off = LongitudinalPlanner(cp)
      p_off.curve_braking_assist = _make_cba(Params(d_off), enabled=False, stock_slowdown=False)
      for _ in range(25):
        now += 50_000_000
        sm_loop = _make_sm(v_ego=12.0, v_cruise_kph=120.0, e2e_accel=0.2,
                           pos_x=[12.0 * t for t in t_idxs],
                           vel_x=[14.0 for _ in t_idxs],
                           ori_z=[0.224 for _ in t_idxs], now_ns=now)
        p_on.update(sm_loop, now_ns=now)
        p_off.update(sm_loop, now_ns=now)
      self.assertLess(p_on.output_a_target, p_off.output_a_target - 0.35)
      self.assertAlmostEqual(p_off.output_a_target, 0.2, delta=0.05)
      self.assertEqual(p_off.accel_boost_added, 0.0)

  def test_no_cruise_setpoint_false_trigger_and_no_post_confirmation_latch(self):
    # Driving 74.9 mph (33.5 m/s) with 80 mph (35.8 m/s) cruise on R=440 m bend (k=0.00227, lat@v_ego=2.55 < 2.8)
    # must stay completely inactive.
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    now = 10_000_000_000
    for _ in range(40):
      now += 50_000_000
      sm = _make_sm(v_ego=33.5, v_cruise_kph=128.7, yaw_rate=0.076, e2e_accel=0.0, now_ns=now)
      out, active = cba.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=35.8, reset_state=False, now_ns=now)
      self.assertFalse(active)
      self.assertFalse(cba.curve_sustained)
      self.assertEqual(out, 0.0)

    # Confirm on tight bend, then ease back to mild R=550 m bend: braking must release within ~0.5 s (not latch >2 s).
    for _ in range(5):
      now += 50_000_000
      sharp = _make_sm(v_ego=33.5, v_cruise_kph=120.0, yaw_rate=0.14, e2e_accel=0.0, now_ns=now)
      _, active = cba.update(sharp, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
    self.assertTrue(active)
    released_at = None
    for i in range(1, 20):
      now += 50_000_000
      mild = _make_sm(v_ego=33.5, v_cruise_kph=120.0, yaw_rate=0.061, e2e_accel=0.0, now_ns=now)
      _, active = cba.update(mild, a_e2e=0.0, a_prev=-0.5, v_cruise=33.3, reset_state=False, now_ns=now)
      if not active:
        released_at = i
        break
    self.assertIsNotNone(released_at)
    self.assertLessEqual(released_at, 12)  # <= 0.6 s

  def test_no_stock_offset_from_rejected_frames(self):
    for enabled in (True, False):
      for fault in ('invalid', 'dead', 'late', 'future', 'missing', 'backwards'):
        with self.subTest(enabled=enabled, fault=fault):
          planner = LongitudinalPlanner(_crv_cp())
          cba = planner.curve_braking_assist = _make_cba(self.params, enabled=enabled)
          now = 10_000_000_000
          before_fault = now + 30 * 50_000_000
          for i in range(36):
            now += 50_000_000
            sm = _make_sm(v_ego=12., e2e_accel=.05, vel_x=[14.] * 33, ori_z=[.224] * 33, now_ns=now)
            if i >= 30:
              sm.valid['modelV2'] = fault != 'invalid'
              sm.alive['modelV2'] = fault != 'dead'
              sm.logMonoTime['modelV2'] = {'late': now - 310_000_000, 'future': now + 1, 'missing': 0,
                                           'backwards': before_fault - 1}.get(fault, now)
            planner.update(sm, now_ns=now)
            if i >= 30:
              self.assertFalse(cba.curve_sustained)
              self.assertEqual(planner.curve_speed.accel_offset, 0.)
              self.assertEqual(planner.accel_boost_added, 0.)
          now += 50_000_000
          planner.update(_make_sm(v_ego=12., e2e_accel=.05, now_ns=now), now_ns=now)
          self.assertEqual(planner.curve_speed.accel_offset, 0.)
          # Honda release smoothing may still be unwinding prior valid stock braking.
          if enabled:
            self.assertGreaterEqual(planner.output_a_target, .049)

  def test_repeated_frame_holds_both_ramps_and_expires(self):
    for enabled in (True, False):
      for republished in (True, False):
        with self.subTest(enabled=enabled, republished=republished):
          planner = LongitudinalPlanner(_crv_cp())
          cba = planner.curve_braking_assist = _make_cba(self.params, enabled=enabled)
          now = 10_000_000_000
          for _ in range(3):
            now += 50_000_000
            sm = _make_sm(yaw_rate=.3, now_ns=now)
            md = sm['modelV2'].as_builder()
            md.timestampEof = now + 2_000_000_000  # camera BOOTTIME can differ from MONOTONIC
            sm.data['modelV2'] = md.as_reader()
            planner.update(sm, now_ns=now)
          self.assertEqual(cba.active, enabled)
          before = cba.a_target, planner.curve_speed.accel_offset, list(cba.entry_hits)
          self.assertLess(min(before[:2]), 0.)
          for tick in range(1, 7):
            if republished:
              sm.logMonoTime['modelV2'] = now + tick * 50_000_000
            planner.update(sm, now_ns=now + tick * 50_000_000)
            self.assertEqual((cba.a_target, planner.curve_speed.accel_offset, list(cba.entry_hits)), before)
          planner.update(sm, now_ns=now + 300_000_001)
          self.assertFalse(cba.active)
          self.assertEqual(cba.last_delta, 0.)
          self.assertEqual(planner.curve_speed.accel_offset, 0.)

  def test_gap_after_activation_requires_fresh_confirmation(self):
    cba = _make_cba(self.params)
    now = 10_000_000_000
    for _ in range(15):
      now += 50_000_000
      sm = _make_sm(yaw_rate=.3, now_ns=now)
      cba.update(sm, a_e2e=0., a_prev=0., v_cruise=33., reset_state=False, now_ns=now)
    self.assertTrue(cba.active)
    now += 500_000_000
    for expected in (False, False, True):
      now += 50_000_000
      sm = _make_sm(yaw_rate=.3, now_ns=now)
      _, active = cba.update(sm, a_e2e=0., a_prev=0., v_cruise=33., reset_state=False, now_ns=now)
      self.assertEqual(active, expected)

  def test_duplicate_preserves_stronger_model_braking_and_driver_override(self):
    cba = _make_cba(self.params)
    for i in range(3):
      now = 10_000_000_000 + i * 50_000_000
      sm = _make_sm(yaw_rate=.3, now_ns=now)
      cba.update(sm, a_e2e=0., a_prev=0., v_cruise=33., reset_state=False, now_ns=now)
    target = cba.a_target
    self.assertLess(target, 0.)
    self.assertEqual(cba.update(sm, a_e2e=-3., a_prev=0., v_cruise=33., reset_state=False, now_ns=now), (-3., False))
    self.assertEqual(cba.a_target, target)
    self.assertEqual(cba.update(sm, a_e2e=0., a_prev=0., v_cruise=33., reset_state=False, now_ns=now), (target, True))
    override = _make_sm(yaw_rate=.3, brake=True, now_ns=now)
    self.assertEqual(cba.update(override, a_e2e=0., a_prev=0., v_cruise=33., reset_state=False, now_ns=now), (0., False))
    self.assertFalse(cba.active)

  def test_timid_model_speed_does_not_trigger_braking_above_geometry_target(self):
    # Curve curvature k = 0.00625 (R = 160 m) -> at CurveComfort = 2.5 m/s^2, v_lat = 20.0 m/s.
    # Driving at v_ego = 18.0 m/s (< 20.0 m/s) with a timid model velocity.x = 10.0 m/s
    # must NOT trigger CurveBrakingAssist; negative model desiredAcceleration still passes through.
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    t_idxs = list(ModelConstants.T_IDXS)
    now = 10_000_000_000
    for _ in range(10):
      now += 50_000_000
      sm = _make_sm(v_ego=18.0, v_cruise_kph=120.0, e2e_accel=0.0,
                    pos_x=[18.0 * t for t in t_idxs],
                    vel_x=[10.0 for _ in t_idxs],
                    ori_z=[0.0625 for _ in t_idxs], now_ns=now)
      out, active = cba.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
      self.assertFalse(active)
      self.assertEqual(out, 0.0)
    self.assertTrue(cba.curve_sustained)
    now += 50_000_000
    sm_brake = _make_sm(v_ego=18.0, v_cruise_kph=120.0, e2e_accel=-1.2,
                        pos_x=[18.0 * t for t in t_idxs],
                        vel_x=[10.0 for _ in t_idxs],
                        ori_z=[0.0625 for _ in t_idxs], now_ns=now)
    out, active = cba.update(sm_brake, a_e2e=-1.2, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
    self.assertFalse(active)
    self.assertEqual(out, -1.2)

  def test_confirmation_rejects_duplicate_gapped_and_invalid_model_frames(self):
    # 1. Same model_ns repeated 5 times never confirms.
    cba = _make_cba(self.params, enabled=True, comfort=2.5)
    same_sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0, now_ns=10_000_000_000)
    for _ in range(5):
      _, active = cba.update(same_sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=10_000_000_000)
      self.assertFalse(active)
      self.assertFalse(cba.curve_sustained)

    # 2. Two qualifying frames, 550 ms stall, then one qualifying frame never confirms.
    now = 11_000_000_000
    for _ in range(2):
      now += 50_000_000
      sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0, now_ns=now)
      cba.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
    now += 550_000_000
    sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0, now_ns=now)
    _, active = cba.update(sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=now)
    self.assertFalse(active)
    self.assertFalse(cba.curve_sustained)

    # 3. Invalid, dead, or stale modelV2 resets and never confirms.
    for kw in (dict(model_valid=False), dict(model_alive=False)):
      cba_bad = _make_cba(self.params, enabled=True, comfort=2.5)
      t = 12_000_000_000
      for _ in range(5):
        t += 50_000_000
        bad = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0, now_ns=t, **kw)
        _, active = cba_bad.update(bad, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=t)
        self.assertFalse(active)
    stale_sm = _make_sm(v_ego=30.0, v_cruise_kph=120.0, yaw_rate=0.30, e2e_accel=0.0, now_ns=13_000_000_000)
    _, active = cba.update(stale_sm, a_e2e=0.0, a_prev=0.0, v_cruise=33.3, reset_state=False, now_ns=13_550_000_000)
    self.assertFalse(active)
    self.assertFalse(cba.curve_sustained)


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

    # Default planner is StarPilot -> stock-only CurveBrakingAssist / CurveComfort / StockCurveSlowdown are grayed out & refuse writes.
    self.params.put_bool("UseStarPilotLongitudinalPlanner", True, block=True)
    snap_sp = snap()
    self.assertFalse(snap_sp[KEY].available)
    self.assertFalse(snap_sp[COMFORT_KEY].available)
    self.assertFalse(snap_sp[STOCK_CURVE_SLOWDOWN_KEY].available)
    self.assertFalse(self.owner.apply(FeatureSettingsRequest(KEY, None, "On")))
    self.assertFalse(self.owner.apply(FeatureSettingsRequest(COMFORT_KEY, None, "2.2")))
    self.assertFalse(self.owner.apply(FeatureSettingsRequest(STOCK_CURVE_SLOWDOWN_KEY, None, "Off")))

    # Switch to stock planner -> available and writable.
    self.params.put_bool("UseStarPilotLongitudinalPlanner", False, block=True)
    s1 = snap()
    self.assertTrue(s1[KEY].available)
    self.assertEqual(s1[KEY].value, "Off")
    self.assertTrue(s1[COMFORT_KEY].available)
    self.assertEqual(s1[COMFORT_KEY].value, "2.5")
    self.assertTrue(s1[STOCK_CURVE_SLOWDOWN_KEY].available)
    self.assertEqual(s1[STOCK_CURVE_SLOWDOWN_KEY].value, "On")

    self.assertTrue(self.owner.apply(FeatureSettingsRequest(KEY, None, "On")))
    self.assertTrue(self.owner.apply(FeatureSettingsRequest(COMFORT_KEY, None, "2.2")))
    self.assertTrue(self.owner.apply(FeatureSettingsRequest(STOCK_CURVE_SLOWDOWN_KEY, None, "Off")))
    self.assertFalse(self.owner.apply(FeatureSettingsRequest(COMFORT_KEY, b"2.2", "9.9")))

    s2 = snap()
    self.assertEqual(s2[KEY].value, "On")
    self.assertEqual(s2[COMFORT_KEY].value, "2.2")
    self.assertEqual(s2[STOCK_CURVE_SLOWDOWN_KEY].value, "Off")


if __name__ == '__main__':
  unittest.main()
