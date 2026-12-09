from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.longitudinal.crv_launch import (
  AGGRESSIVE_PROFILE,
  RELAXED_PROFILE,
  STANDARD_PROFILE,
  TURN_ACCEL_FLOOR,
  CrvSmoothLaunch,
  accel_envelope,
  comfort_accel,
  comfort_jerk,
  eligible,
  freeway_weight,
  glide_jerk,
  turn_scale,
)

P = log.LongitudinalPersonality


def _cp(fingerprint="HONDA_CRV_5G", op_long=True):
  return SimpleNamespace(
    carFingerprint=fingerprint,
    openpilotLongitudinalControl=op_long,
    passive=False,
    dashcamOnly=False,
    notCar=False,
  )


def test_only_eligible_for_crv_5g_with_op_long():
  assert eligible(_cp("HONDA_CRV_5G", True))
  assert not eligible(_cp("HONDA_CRV_5G", False))
  assert not eligible(_cp("HONDA_CIVIC_BOSCH", True))
  shaper = CrvSmoothLaunch(_cp("HONDA_CIVIC_BOSCH", True), DT_MDL)
  assert shaper.step(target=2.0, prev_target=0.0, v_ego=0.0, v_cruise=18.0, personality=P.standard,
                     standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 2.0


def test_continuous_all_speed_comfort_curves_strictly_smooth_0_to_90mph():
  city_speeds = [0.5 * i for i in range(45)]  # 0.0 -> 22.0 m/s (0 -> 49.2 mph, <= 50 mph)
  hwy_speeds = [0.5 * i for i in range(85)]   # 0.0 -> 42.0 m/s (0 -> 94 mph)

  for vc, speeds in ((22.4, city_speeds), (31.3, hwy_speeds)):
    std_a = [comfort_accel(v, STANDARD_PROFILE, vc) for v in speeds]
    std_j = [comfort_jerk(v, STANDARD_PROFILE, vc) for v in speeds]
    rel_a = [comfort_accel(v, RELAXED_PROFILE, vc) for v in speeds]
    agg_a = [comfort_accel(v, AGGRESSIVE_PROFILE, vc) for v in speeds]

    assert all(b <= a for a, b in zip(std_a[:-1], std_a[1:], strict=True))
    assert all(b <= a for a, b in zip(std_j[:-1], std_j[1:], strict=True))
    assert max(a - b for a, b in zip(std_a[:-1], std_a[1:], strict=True)) < 0.05
    for ra, sa, aa in zip(rel_a, std_a, agg_a, strict=True):
      assert ra <= sa < aa

  assert freeway_weight(22.4, 22.4) == 0.0
  assert freeway_weight(26.8, 26.8) == 1.0
  assert comfort_accel(0.0, RELAXED_PROFILE) >= 1.00
  assert comfort_accel(0.0, STANDARD_PROFILE) >= 1.25
  assert comfort_accel(0.0, AGGRESSIVE_PROFILE) >= 1.45
  # City (<= 50 mph set) tapers cleanly by 35 mph toward 45 mph set speed, while Freeway (>= 60 mph set) stays responsive
  assert accel_envelope(15.6, 20.12, 0.0, STANDARD_PROFILE) <= 0.69
  assert comfort_accel(15.6, STANDARD_PROFILE, 31.3) >= 0.98
  assert 0.70 <= comfort_accel(31.3, STANDARD_PROFILE, 31.3) <= 0.78
  assert glide_jerk(15.0, RELAXED_PROFILE, 20.12) < glide_jerk(15.0, STANDARD_PROFILE, 20.12) < glide_jerk(15.0, AGGRESSIVE_PROFILE, 20.12)
  assert glide_jerk(15.0, STANDARD_PROFILE, 22.4) == pytest.approx(0.050)
  assert glide_jerk(28.0, STANDARD_PROFILE, 31.3) == pytest.approx(0.075)


def test_scurve_ease_in_and_ease_out_across_low_and_high_speeds():
  for v_ego, v_cruise in ((8.0, 20.0), (28.0, 35.0)):
    shaper = CrvSmoothLaunch(_cp(), DT_MDL)
    prev = 0.15
    outs = []
    for _ in range(50):
      out = shaper.step(target=1.5, prev_target=prev, v_ego=v_ego, v_cruise=v_cruise, personality=P.standard,
                        standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
      outs.append(out)
      prev = out

    jerks = [(b - a) / DT_MDL for a, b in zip([0.15] + outs[:-1], outs, strict=True)]
    env = accel_envelope(v_ego, v_cruise, 0.0, STANDARD_PROFILE)
    assert max(jerks) <= comfort_jerk(v_ego, STANDARD_PROFILE, v_cruise) + 1e-6
    assert max(outs) <= env + 1e-6 and outs[-1] == pytest.approx(env, abs=0.01)

  # Smooth standstill launch reaches >= 0.70 m/s^2 within <= 1.0 s and settles cleanly at a_vals[0]
  launch = CrvSmoothLaunch(_cp(), DT_MDL)
  prev = 0.0
  breakaway_s = None
  for tick in range(40):
    prev = launch.step(target=1.6, prev_target=prev, v_ego=0.0, v_cruise=2.2, personality=P.standard,
                       standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
    if prev >= 0.70 and breakaway_s is None:
      breakaway_s = (tick + 1) * DT_MDL
  assert breakaway_s is not None and breakaway_s <= 1.0
  assert prev == pytest.approx(comfort_accel(0.0, STANDARD_PROFILE), abs=1e-3)


def test_kinematic_glide_tapers_smoothly_to_set_speed():
  MPH = 0.44704
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  for v in (10.0, 20.0, 35.0):
    # At v_ego == v_cruise (dv = 0), positive throttle ceiling tapers cleanly to 0.0
    assert accel_envelope(v, v, 0.0, STANDARD_PROFILE) == pytest.approx(0.0, abs=1e-9)
    assert shaper.step(target=1.5, prev_target=0.1, v_ego=v, v_cruise=v, personality=P.standard,
                       standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 0.0
    # At small positive gap (dv = 0.20 m/s), glide >= 0.10 m/s^2 so small recovery nudges pass through
    assert accel_envelope(v, v + 0.20, 0.0, STANDARD_PROFILE) >= 0.10

  # Across 35 -> 45 mph (v_cruise = 20.12 m/s, City mode), accel_envelope tapers monotonically to 0.0
  vc_45 = 45.0 * MPH
  e35, e40, e42, e43, e44, e45 = [accel_envelope(m * MPH, vc_45, 0.0, STANDARD_PROFILE) for m in (35, 40, 42, 43, 44, 45)]
  assert 0.80 <= accel_envelope(20.0 * MPH, vc_45, 0.0, STANDARD_PROFILE) <= 0.85
  assert 0.60 <= e35 <= 0.65
  assert 0.45 <= e40 <= 0.50
  assert e35 > e40 > e42 > e43 > e44 > e45 == pytest.approx(0.0, abs=1e-9)

  # Freeway (65 mph set) keeps firmer approach accel 5 mph below set speed than City (45 mph set)
  e_city_5_below = accel_envelope(40.0 * MPH, 45.0 * MPH, 0.0, STANDARD_PROFILE)
  e_hwy_5_below = accel_envelope(60.0 * MPH, 65.0 * MPH, 0.0, STANDARD_PROFILE)
  assert e_hwy_5_below > e_city_5_below

  # Standstill (v_ego = 0.0) keeps full base launch accel even with low set speed
  assert accel_envelope(0.0, 2.2, 0.0, STANDARD_PROFILE) == pytest.approx(comfort_accel(0.0, STANDARD_PROFILE))


def test_turn_lateral_accel_softens_mid_corner_and_blooms_on_exit():
  assert TURN_ACCEL_FLOOR < turn_scale(2.2) < 0.75
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  # Mid-corner at 20 mph (9.0 m/s, ay = 2.2 m/s^2) softens cap vs straight road
  straight_env = accel_envelope(9.0, 20.0, 0.0, STANDARD_PROFILE)
  corner_env = accel_envelope(9.0, 20.0, 2.2, STANDARD_PROFILE)
  assert TURN_ACCEL_FLOOR * straight_env < corner_env < 0.75 * straight_env

  out_corner = shaper.step(target=1.2, prev_target=1.2, v_ego=9.0, v_cruise=20.0, personality=P.standard,
                           standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False,
                           lat_accel=2.2)
  assert out_corner == pytest.approx(corner_env)

  # Exiting turn (ay -> 0): blooms linearly at comfort_jerk instead of jumping instantaneously
  out_exit_1 = shaper.step(target=1.2, prev_target=out_corner, v_ego=9.0, v_cruise=20.0, personality=P.standard,
                           standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False,
                           lat_accel=0.0)
  assert 0.0 < out_exit_1 - out_corner <= comfort_jerk(9.0, STANDARD_PROFILE) * DT_MDL + 1e-6


def test_braking_override_throttle_drop_and_edge_inputs():
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  out = shaper.step(target=1.0, prev_target=0.2, v_ego=10.0, v_cruise=20.0, personality=P.standard,
                    standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert out == pytest.approx(0.2 + comfort_jerk(10.0, STANDARD_PROFILE) * DT_MDL)

  # Decreasing positive target drops immediately (zero lag on throttle lift)
  drop = shaper.step(target=0.10, prev_target=0.60, v_ego=10.0, v_cruise=20.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert drop == 0.10

  # Negative targets, should_stop, brake_pressed, reset_state, gas_pressed pass through exact
  for kw in (
    dict(target=-1.5, should_stop=False, brake_pressed=False, reset_state=False, gas_pressed=False),
    dict(target=0.4, should_stop=True, brake_pressed=False, reset_state=False, gas_pressed=False),
    dict(target=0.4, should_stop=False, brake_pressed=True, reset_state=False, gas_pressed=False),
    dict(target=0.4, should_stop=False, brake_pressed=False, reset_state=True, gas_pressed=False),
    dict(target=0.4, should_stop=False, brake_pressed=False, reset_state=False, gas_pressed=True),
  ):
    res = shaper.step(prev_target=0.2, v_ego=10.0, v_cruise=20.0, personality=P.standard, standstill=False, **kw)
    assert res == kw["target"]

  # Gas-release handoff ramps cleanly at comfort_jerk
  handoff_1 = shaper.step(target=1.2, prev_target=0.35, v_ego=12.0, v_cruise=20.0, personality=P.standard,
                          standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert handoff_1 == pytest.approx(0.35 + comfort_jerk(12.0, STANDARD_PROFILE) * DT_MDL)

  # Malformed edge inputs (negative v_ego, NaN lat_accel, NaN prev_target, NaN target) never crash
  edge = CrvSmoothLaunch(_cp(), DT_MDL)
  assert edge.step(target=1.0, prev_target=float("nan"), v_ego=-0.01, v_cruise=15.0, personality=P.standard,
                   standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False,
                   lat_accel=float("nan")) == pytest.approx(comfort_jerk(0.0, STANDARD_PROFILE) * DT_MDL)
  import math
  assert math.isnan(edge.step(target=float("nan"), prev_target=0.0, v_ego=10.0, v_cruise=15.0, personality=P.standard,
                              standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False))


def test_crv_follow_distance_cycles_and_resets_on_galaxy_personality_change(tmp_path):
  from openpilot.starpilot.longitudinal.crv_follow_distance import CrvFollowDistance, cycle_bar, read_bar

  store = str(tmp_path / "crv_follow_distance.json")
  cp = _cp()
  reader = CrvFollowDistance(cp, path=store)
  assert reader.enabled

  # Default matches Galaxy Standard (1 -> 1.25s)
  assert read_bar(1, path=store) == 1
  assert reader.follow_seconds(1) == pytest.approx(1.25)

  # Wheel Distance button cycles 1 -> 0 -> 2 -> 1 without touching personality
  assert cycle_bar(1, -1, path=store) == 0
  assert reader.bar(1) == 0 and reader.follow_seconds(1) == pytest.approx(0.95)
  assert cycle_bar(1, -1, path=store) == 2
  assert reader.bar(1) == 2 and reader.follow_seconds(1) == pytest.approx(1.65)
  assert cycle_bar(1, -1, path=store) == 1
  assert reader.bar(1) == 1 and reader.follow_seconds(1) == pytest.approx(1.25)

  # Changing Galaxy personality (Standard 1 -> Aggressive 0) adopts 0 (0.95s),
  # and cycling on the wheel then adjusts follow distance within Aggressive (0 -> 2)
  assert cycle_bar(1, -1, path=store) == 0  # stale wheel selection from Standard
  assert reader.bar(0) == 0 and reader.follow_seconds(0) == pytest.approx(0.95)
  assert cycle_bar(0, -1, path=store) == 2
  assert reader.bar(0) == 2 and reader.follow_seconds(0) == pytest.approx(1.65)

  # Non-CR-V cars stay disabled and follow personality directly
  other = CrvFollowDistance(_cp("HONDA_CIVIC_BOSCH", True), path=store)
  assert not other.enabled and other.bar(1) == 1 and other.follow_seconds(1) == pytest.approx(1.25)


def test_crv_5g_decoupled_follow_distance_preserves_standard_and_galaxy_aggressive(tmp_path):
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.selfdrive.controls.lib.accel_boost import ACCEL_BOOST_INITIAL
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.starpilot.longitudinal.crv_follow_distance import CrvFollowDistance, cycle_bar
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

  cp = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)
  store = str(tmp_path / "crv_follow_distance.json")

  from openpilot.common.prefix import OpenpilotPrefix

  def run_launch(personality):
    with OpenpilotPrefix():
      planner = LongitudinalPlanner(cp)
      planner.crv_follow_distance = CrvFollowDistance(cp, path=store)
      outputs = []
      for tick in range(45):
        now = NOW + tick * 50_000_000
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
        sm['selfdriveState'].personality = personality
        sm['selfdriveState'].experimentalMode = True
        sm['carState'].standstill = tick < 2
        sm['carState'].vEgo = min(10.0, max(0.0, (tick - 2) * 0.2))
        sm['carState'].vCruise = 72.0
        sm['modelV2'].action.desiredAcceleration = 2.0
        planner.update(sm, now_ns=now, drive_id=DRIVE)
        outputs.append(float(planner.output_a_target))
      return planner, outputs

  # Galaxy Standard (1): wheel Close (0 -> 0.95s) vs wheel Far (2 -> 1.65s) keep identical Standard behavior
  assert cycle_bar(1, -1, path=store) == 0
  p_close, out_close = run_launch(P.standard)
  assert cycle_bar(1, -1, path=store) == 2
  p_far, out_far = run_launch(P.standard)

  assert float(p_close.mpc.params[0, 4]) == pytest.approx(0.95)
  assert float(p_far.mpc.params[0, 4]) == pytest.approx(1.65)
  assert p_close.accel_boost.total_boost == 0.0 and p_far.accel_boost.total_boost == 0.0
  assert p_close.mpc._cached_cost_weights == p_far.mpc._cached_cost_weights
  assert out_close == pytest.approx(out_far, abs=1e-6)
  assert 0.85 <= max(out_close) <= 1.26

  # Switching Galaxy to Aggressive (0) enables native Aggressive behavior & adopts 0.95s default
  p_agg, out_agg = run_launch(P.aggressive)
  assert float(p_agg.mpc.params[0, 4]) == pytest.approx(0.95)
  assert p_agg.accel_boost.total_boost == pytest.approx(ACCEL_BOOST_INITIAL)
  assert p_agg.mpc._cached_cost_weights != p_close.mpc._cached_cost_weights
  assert max(out_agg) >= max(out_close) - 1e-6

  # Wheel adjustment while Galaxy is Aggressive changes t_follow to 1.65s while staying Aggressive
  assert cycle_bar(0, -1, path=store) == 2
  p_agg_far, out_agg_far = run_launch(P.aggressive)
  assert float(p_agg_far.mpc.params[0, 4]) == pytest.approx(1.65)
  assert out_agg_far == pytest.approx(out_agg, abs=1e-6)


def test_crv_wheel_feature_exposes_both_follow_distance_and_personality(tmp_path):
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.common.params import Params
  from openpilot.starpilot.controllers.wheel_actions import ACTIONS, DELIVERED_ACTIONS, capture
  from openpilot.starpilot.ui.wheel_feature import WheelFeature

  assert ACTIONS["Cycle personality"] == 1
  assert ACTIONS["Cycle follow distance"] == 15
  assert 15 in DELIVERED_ACTIONS

  class FakeOwner:
    def __init__(self, cp, params):
      self._cp = cp
      self.params = params
    def vehicle_params(self): return self._cp
    def configuration_vehicle(self): return False
    def configuration_longitudinal(self): return True
    def longitudinal_available(self): return True
    def authority(self, _): return True

  params = Params(str(tmp_path))
  params.put("DistanceButtonControl", 15, block=True)
  captured = capture(params)
  assert captured is not None and captured["DistanceButtonControl"] == 15

  cp_crv = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)
  cp_civic = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)

  wf_crv = WheelFeature(FakeOwner(cp_crv, params))
  crv_choices = wf_crv.choices("DistanceButtonControl")
  assert "Cycle personality" in crv_choices and "Cycle follow distance" in crv_choices
  dist_row = next(r for r in wf_crv.rows() if r.key == "wheel:DistanceButtonControl")
  assert dist_row.value == "Cycle follow distance"

  wf_civic = WheelFeature(FakeOwner(cp_civic, params))
  civic_choices = wf_civic.choices("DistanceButtonControl")
  assert "Cycle personality" in civic_choices and "Cycle follow distance" not in civic_choices


def test_crv_5g_set_speed_assist_holds_gentle_freeway_curves_and_fades_tight_curves():
  from openpilot.starpilot.longitudinal.set_speed_assist.controller import SetSpeedAssistController
  from openpilot.starpilot.longitudinal.set_speed_assist.tests.helpers import FakeParams, build_sm, T_IDXS

  # Gentle freeway bend (v=31 m/s ~69 mph, lat=1.5 m/s^2): highway_curve_fade keeps full lift, default fades to 0
  ctl_hwy = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  ctl_def = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  sm_gentle = build_sm(31.0, yaw_rate=1.5 / 31.0)
  for _ in range(100):
    out_hwy = ctl_hwy.update(sm_gentle, a_model=0.0, a_chill=0.5, is_e2e=True, reset_state=False,
                             steer_lat_accel=1.5, highway_curve_fade=True)
    out_def = ctl_def.update(sm_gentle, a_model=0.0, a_chill=0.5, is_e2e=True, reset_state=False,
                             steer_lat_accel=1.5, highway_curve_fade=False)
  assert out_hwy == pytest.approx(0.5, abs=1e-5)
  assert out_def == pytest.approx(0.0, abs=1e-6)

  # Tight freeway bend / ramp (lat=2.6 m/s^2 >= 2.5): fades cleanly to 0
  sm_tight = build_sm(31.0, yaw_rate=2.6 / 31.0)
  for _ in range(100):
    out_tight = ctl_hwy.update(sm_tight, a_model=0.0, a_chill=0.5, is_e2e=True, reset_state=False,
                               steer_lat_accel=2.6, highway_curve_fade=True)
  assert out_tight == pytest.approx(0.0, abs=1e-6)

  # City curve (v=12 m/s ~27 mph, lat=1.5 m/s^2 >= 1.3 city hi): fades earlier than freeway
  ctl_city = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  sm_city = build_sm(12.0, yaw_rate=1.5 / 12.0)
  for _ in range(100):
    out_city = ctl_city.update(sm_city, a_model=0.0, a_chill=0.5, is_e2e=True, reset_state=False,
                               steer_lat_accel=1.5, highway_curve_fade=True)
  assert out_city == pytest.approx(0.0, abs=1e-6)

  # Far 6-10 s horizon curve on freeway does NOT trigger early fade past 5 s
  ctl_far = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  far_yr = np.where(T_IDXS >= 6.0, 2.0 / 26.0, 0.0)
  sm_far = build_sm(26.0, yaw_rate=far_yr)
  for _ in range(100):
    out_far = ctl_far.update(sm_far, a_model=0.0, a_chill=0.5, is_e2e=True, reset_state=False,
                             steer_lat_accel=0.0, highway_curve_fade=True)
  assert out_far == pytest.approx(0.5, abs=1e-5)

  # CR-V early takeoff lift engages when model says GO (a_model >= 0.08 and vel accelerates), never at red light
  ctl_launch = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  ctl_other = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  sm_go = build_sm(0.0, plan_v=np.linspace(0.0, 6.0, len(T_IDXS)))
  for _ in range(10):
    out_crv_go = ctl_launch.update(sm_go, a_model=0.12, a_chill=1.2, is_e2e=True, reset_state=False,
                                   highway_curve_fade=True)
    out_other_go = ctl_other.update(sm_go, a_model=0.12, a_chill=1.2, is_e2e=True, reset_state=False,
                                    highway_curve_fade=False)
  assert out_crv_go > 0.50
  assert out_other_go == pytest.approx(0.12, abs=1e-6)

  ctl_stop = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  sm_red = build_sm(0.0, plan_v=np.zeros(len(T_IDXS)))
  assert ctl_stop.update(sm_red, a_model=0.0, a_chill=1.2, is_e2e=True, reset_state=False,
                         highway_curve_fade=True) == pytest.approx(0.0)

  # Safety: even with highway_curve_fade=True, SetSpeedAssist yields immediately at stock GAIN_BP (-0.30 m/s^2)
  ctl_yield = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True), dt=DT_MDL)
  sm_coast = build_sm(20.0, plan_v=np.full(len(T_IDXS), 20.0))
  for _ in range(30):
    ctl_yield.update(sm_coast, a_model=0.0, a_chill=0.25, is_e2e=True, reset_state=False, highway_curve_fade=True)
  assert ctl_yield.gain == pytest.approx(1.0)
  out_yield = ctl_yield.update(sm_coast, a_model=-0.30, a_chill=0.25, is_e2e=True, reset_state=False,
                               highway_curve_fade=True)
  assert ctl_yield.gain == pytest.approx(0.0)
  assert out_yield == pytest.approx(-0.30)


def test_crv_5g_planner_does_not_choke_launch():
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

  cp_crv = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)
  with OpenpilotPrefix():
    planner = LongitudinalPlanner(cp_crv)
    assert planner.crv_launch.enabled
    assert not hasattr(planner, "crv_far_follow")
    outputs = []
    for tick in range(16):
      now = NOW + tick * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm['selfdriveState'].personality = P.standard
      sm['selfdriveState'].experimentalMode = True
      sm['carState'].standstill = tick < 2
      sm['carState'].vEgo = 0.0 if tick < 2 else (tick - 2) * 0.25
      sm['carState'].vCruise = 72.0
      sm['modelV2'].action.desiredAcceleration = 2.0
      planner.update(sm, now_ns=now, drive_id=DRIVE)
      outputs.append(float(planner.output_a_target))
    assert max(outputs) >= 0.55


def test_crv_5g_closer_stop_gap_in_mpc_and_bosch_a_stop_gap():
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
  from openpilot.starpilot.longitudinal import bosch_a_stop_gap as sg

  def solve_mpc(v_lead, reduction):
    mpc = LongitudinalMpc()
    mpc.set_cur_state(1.0, 0.0)
    lead = SimpleNamespace(present=True, radar=True, dRel=10.0, vLead=v_lead, aLeadK=0.0, aLeadTau=1.5, modelProb=0.99)
    radar = SimpleNamespace(leadOne=lead, leadTwo=SimpleNamespace(present=False))
    mpc.update(radar, stop_distance_reduction_m=reduction)
    assert mpc.solution_status == 0
    return mpc

  base = solve_mpc(0.0, 0.0)
  closer = solve_mpc(0.0, 1.5)
  assert (closer.params[:, 2] - base.params[:, 2]).tolist() == pytest.approx([1.5] * len(base.params), abs=1e-9)

  # Tapers cleanly to 0 above v_lead = 5.0 m/s
  base_fast = solve_mpc(6.0, 0.0)
  closer_fast = solve_mpc(6.0, 1.5)
  assert closer_fast.params[:, 2].tolist() == pytest.approx(base_fast.params[:, 2].tolist(), abs=1e-12)

  # BoschAStopGap: CR-V 5G does NOT hold at 6.5 m (lets car roll closer), whereas Civic still holds
  crv_cp = SimpleNamespace(brand="honda", carFingerprint="HONDA_CRV_5G", openpilotLongitudinalControl=True, radarUnavailable=False)
  civic_cp = SimpleNamespace(brand="honda", carFingerprint="HONDA_CIVIC_BOSCH", openpilotLongitudinalControl=True, radarUnavailable=False)
  l_far = SimpleNamespace(present=True, radar=True, dRel=6.5, vLead=0.0)
  l_close = SimpleNamespace(present=True, radar=True, dRel=4.8, vLead=0.0)

  crv_gap = sg.BoschAStopGap(crv_cp)
  civic_gap = sg.BoschAStopGap(civic_cp)
  assert crv_gap.step(lead_one=l_far, lead_two=SimpleNamespace(present=False), target=0.1, should_stop=False,
                      v_ego=0.2, standstill=False, reset_state=False) == (0.1, False)
  assert not crv_gap.holding
  assert civic_gap.step(lead_one=l_far, lead_two=SimpleNamespace(present=False), target=0.1, should_stop=False,
                        v_ego=0.2, standstill=False, reset_state=False) == (sg.NO_GAS_ACCEL, True)
  assert civic_gap.holding
  assert crv_gap.step(lead_one=l_close, lead_two=SimpleNamespace(present=False), target=0.1, should_stop=False,
                      v_ego=0.2, standstill=False, reset_state=False) == (sg.NO_GAS_ACCEL, True)
  assert crv_gap.holding

  # CR-V releases earlier on lead departure (vLead=0.50 m/s or gap growth +0.30 m at 0.28 m/s) while Civic still holds
  l_move = SimpleNamespace(present=True, radar=True, dRel=4.8, vLead=0.50)
  assert crv_gap.step(lead_one=l_move, lead_two=SimpleNamespace(present=False), target=0.4, should_stop=False,
                      v_ego=0.0, standstill=True, reset_state=False) == (0.4, False)
  assert not crv_gap.holding
  assert civic_gap.step(lead_one=l_move, lead_two=SimpleNamespace(present=False), target=0.4, should_stop=False,
                        v_ego=0.0, standstill=True, reset_state=False) == (sg.NO_GAS_ACCEL, True)
  assert civic_gap.holding

  crv_gap2 = sg.BoschAStopGap(crv_cp)
  assert crv_gap2.step(lead_one=l_close, lead_two=SimpleNamespace(present=False), target=0.1, should_stop=False,
                       v_ego=0.0, standstill=True, reset_state=False) == (sg.NO_GAS_ACCEL, True)
  l_open = SimpleNamespace(present=True, radar=True, dRel=5.10, vLead=0.28)
  assert crv_gap2.step(lead_one=l_open, lead_two=SimpleNamespace(present=False), target=0.4, should_stop=False,
                       v_ego=0.0, standstill=True, reset_state=False) == (0.4, False)
  assert not crv_gap2.holding


def test_crv_far_follow_smoother_calms_highway_chatter_and_bypasses_braking():
  from openpilot.starpilot.longitudinal.crv_follow_distance import CrvFarFollowSmoother

  smoother = CrvFarFollowSmoother(_cp("HONDA_CRV_5G", True), DT_MDL)
  civic = CrvFarFollowSmoother(_cp("HONDA_CIVIC_BOSCH", True), DT_MDL)
  assert not civic.enabled

  none_lead = SimpleNamespace(present=False)
  calm_lead = SimpleNamespace(present=True, dRel=45.0, vLead=29.5, yRel=0.2)
  # First safe tick arms smoother, second consecutive safe tick clamps upward/downward chatter
  assert smoother.step(lead_one=calm_lead, lead_two=none_lead, v_ego=30.0, target=0.5, prev_target=0.0,
                       follow_seconds=0.95, active=True) == pytest.approx(0.5)
  clamped_up = smoother.step(lead_one=calm_lead, lead_two=none_lead, v_ego=30.0, target=0.5, prev_target=0.0,
                             follow_seconds=0.95, active=True)
  assert clamped_up == pytest.approx(1.25 * DT_MDL)
  clamped_dn = smoother.step(lead_one=calm_lead, lead_two=none_lead, v_ego=30.0, target=-0.6, prev_target=0.0,
                             follow_seconds=0.95, active=True)
  assert clamped_dn == pytest.approx(-2.0 * DT_MDL)

  # Urgent close lead or hard braking (< -0.8) bypasses immediately
  urgent_lead = SimpleNamespace(present=True, dRel=30.0, vLead=20.0, yRel=0.1)
  assert smoother.step(lead_one=urgent_lead, lead_two=none_lead, v_ego=30.0, target=-0.5, prev_target=0.0,
                       follow_seconds=0.95, active=True) == pytest.approx(-0.5)
  assert not smoother.safe
  assert smoother.step(lead_one=calm_lead, lead_two=none_lead, v_ego=30.0, target=-1.2, prev_target=0.0,
                       follow_seconds=0.95, active=True) == pytest.approx(-1.2)


def test_crv_5g_imperial_cruise_centers_cluster_speed():
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.common.constants import CV
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

  cp_crv = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)
  cp_civic = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)

  def run_once(cp, v_cruise_kph, is_metric):
    with OpenpilotPrefix():
      Params().put_bool("IsMetric", is_metric, block=True)
      planner = LongitudinalPlanner(cp)
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, NOW - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (NOW - 5_000_000) / 1e9)
      sm['carState'].vEgo = 30.0
      sm['carState'].vCruise = v_cruise_kph
      planner.update(sm, now_ns=NOW, drive_id=DRIVE)
      return planner.planner_cruise_speed

  assert run_once(cp_crv, 116.2, False) * CV.MS_TO_MPH == pytest.approx(71.75, abs=1e-4)
  assert run_once(cp_crv, 121.4, False) * CV.MS_TO_MPH == pytest.approx(74.75, abs=1e-4)
  assert run_once(cp_crv, 116.2, True) * CV.MS_TO_MPH == pytest.approx(116.2 * CV.KPH_TO_MS * CV.MS_TO_MPH, abs=1e-4)
  assert run_once(cp_civic, 116.2, False) * CV.MS_TO_MPH == pytest.approx(116.2 * CV.KPH_TO_MS * CV.MS_TO_MPH, abs=1e-4)


def test_upstream_planner_applies_natural_trim_crv_5g_only():
  import numpy as np
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.starpilot.longitudinal.upstream.planner import LongitudinalPlanner as UpstreamPlanner, T_IDXS_MPC
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import Frame, NOW

  cp_crv = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)
  cp_civic = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)

  def step_seq(cp, accel_cmd):
    with OpenpilotPrefix():
      planner = UpstreamPlanner(cp)
      assert planner.crv_launch.enabled == (str(cp.carFingerprint) == 'HONDA_CRV_5G')
      outs = []
      for tick in range(35):
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, NOW + tick * 50_000_000 - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (NOW + tick * 50_000_000 - 5_000_000) / 1e9)
        sm['carState'].standstill = tick < 2
        sm['carState'].vEgo = min(5.0, max(0.0, (tick - 2) * 0.1))
        sm['carState'].vCruise = 72.0
        sm['selfdriveState'].enabled = True
        sm['selfdriveState'].active = True
        sm['selfdriveState'].experimentalMode = True
        sm['selfdriveState'].personality = P.standard
        sm['modelV2'].action.desiredAcceleration = accel_cmd
        planner.mpc.update = lambda *a, **k: None
        planner.mpc.a_solution = np.full_like(planner.mpc.a_solution, accel_cmd)
        planner.mpc.v_solution = np.maximum(0.0, sm['carState'].vEgo + accel_cmd * T_IDXS_MPC)
        planner.mpc.j_solution = np.zeros_like(planner.mpc.j_solution)
        planner.update(sm)
        outs.append(float(planner.output_a_target))
      return outs

  crv_launch = step_seq(cp_crv, 1.70)
  civic_launch = step_seq(cp_civic, 1.70)
  assert max(crv_launch) <= 1.25 + 1e-6
  assert max(civic_launch) > 1.25

  # Negative braking passes through untouched for HONDA_CRV_5G
  crv_brake = step_seq(cp_crv, -2.0)
  assert min(crv_brake) == pytest.approx(-2.0)
