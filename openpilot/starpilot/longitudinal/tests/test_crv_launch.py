from types import SimpleNamespace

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
  from openpilot.selfdrive.controls.lib.longitudinal_planner import get_max_accel

  speeds = [0.5 * i for i in range(85)]  # 0.0 -> 42.0 m/s (~0 -> 94 mph)
  std_a = [comfort_accel(v, STANDARD_PROFILE) for v in speeds]
  std_j = [comfort_jerk(v, STANDARD_PROFILE) for v in speeds]
  rel_a = [comfort_accel(v, RELAXED_PROFILE) for v in speeds]
  agg_a = [comfort_accel(v, AGGRESSIVE_PROFILE) for v in speeds]

  # Strictly monotonically decreasing and C1-smooth (no piecewise jump discontinuities)
  assert all(b < a for a, b in zip(std_a[:-1], std_a[1:], strict=True))
  assert all(b < a for a, b in zip(std_j[:-1], std_j[1:], strict=True))
  assert max(a - b for a, b in zip(std_a[:-1], std_a[1:], strict=True)) < 0.05

  for v, ra, sa, aa in zip(speeds, rel_a, std_a, agg_a, strict=True):
    assert sa <= float(get_max_accel(v)) + 1e-6
    assert ra <= sa < aa
  assert RELAXED_PROFILE.a_zero >= 1.00 and STANDARD_PROFILE.a_zero >= 1.05 and AGGRESSIVE_PROFILE.a_zero >= 1.25


def test_scurve_ease_in_and_ease_out_across_low_and_high_speeds():
  for v_ego, v_cruise in ((8.0, 20.0), (16.0, 28.0)):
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
    # Soft S-curve ease-in (first frame jerk bounded by snap_up * dt, NOT instantaneous max jerk)
    assert jerks[0] == pytest.approx(STANDARD_PROFILE.snap_up * DT_MDL, abs=1e-6)
    assert max(jerks) <= comfort_jerk(v_ego, STANDARD_PROFILE) + 1e-6
    # Ease-out: approach to envelope decelerates smoothly with zero overshoot
    assert jerks[-1] < jerks[len(jerks) // 4]
    assert max(outs) <= env + 1e-6 and outs[-1] == pytest.approx(env, abs=0.01)

  # Standstill launch even with low target speed reaches >= 0.75 m/s^2 breakaway <= 1.35 s and settles cleanly
  launch = CrvSmoothLaunch(_cp(), DT_MDL)
  prev = 0.0
  breakaway_s = None
  for tick in range(60):
    prev = launch.step(target=1.6, prev_target=prev, v_ego=0.0, v_cruise=2.2, personality=P.standard,
                       standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
    if prev >= 0.75 and breakaway_s is None:
      breakaway_s = (tick + 1) * DT_MDL
  assert breakaway_s is not None and breakaway_s <= 1.35
  assert prev == pytest.approx(STANDARD_PROFILE.a_zero, abs=1e-3)


def test_steady_cruise_holding_and_gap_feathering_never_starves_speed():
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  for v in (10.0, 20.0, 35.0):
    # At v_ego == v_cruise (dv = 0), steady positive cruise demands (<= a_hold) pass through untouched
    assert shaper.step(target=0.30, prev_target=0.30, v_ego=v, v_cruise=v, personality=P.standard,
                       standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 0.30
    assert shaper.step(target=1.5, prev_target=1.5, v_ego=v, v_cruise=v, personality=P.standard,
                       standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == pytest.approx(
      accel_envelope(v, v, 0.0, STANDARD_PROFILE))

  # Envelope rises monotonically as gap dv grows
  envs = [accel_envelope(12.0, 12.0 + dv, 0.0, STANDARD_PROFILE) for dv in (0.0, 1.0, 3.0, 10.0)]
  assert all(b > a for a, b in zip(envs[:-1], envs[1:], strict=True))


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

  # Exiting turn (ay -> 0): blooms softly on S-curve instead of jumping instantaneously
  out_exit_1 = shaper.step(target=1.2, prev_target=out_corner, v_ego=9.0, v_cruise=20.0, personality=P.standard,
                           standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False,
                           lat_accel=0.0)
  assert 0.0 < out_exit_1 - out_corner <= STANDARD_PROFILE.snap_up * DT_MDL ** 2 + 1e-6


def test_braking_override_throttle_drop_and_edge_inputs():
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  # Warm up S-curve jerk state
  out = shaper.step(target=1.0, prev_target=0.2, v_ego=10.0, v_cruise=20.0, personality=P.standard,
                    standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert shaper._jerk > 0.0 and out > 0.2

  # Decreasing positive target drops immediately (zero lag on throttle lift) and resets jerk
  drop = shaper.step(target=0.10, prev_target=0.60, v_ego=10.0, v_cruise=20.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert drop == 0.10 and shaper._jerk == 0.0

  # Negative targets, should_stop, brake_pressed, reset_state, gas_pressed pass through exact and clear _jerk
  for kw in (
    dict(target=-1.5, should_stop=False, brake_pressed=False, reset_state=False, gas_pressed=False),
    dict(target=0.4, should_stop=True, brake_pressed=False, reset_state=False, gas_pressed=False),
    dict(target=0.4, should_stop=False, brake_pressed=True, reset_state=False, gas_pressed=False),
    dict(target=0.4, should_stop=False, brake_pressed=False, reset_state=True, gas_pressed=False),
    dict(target=0.4, should_stop=False, brake_pressed=False, reset_state=False, gas_pressed=True),
  ):
    shaper._jerk = 0.5
    res = shaper.step(prev_target=0.2, v_ego=10.0, v_cruise=20.0, personality=P.standard, standstill=False, **kw)
    assert res == kw["target"] and shaper._jerk == 0.0

  # Gas-release handoff eases in softly without any mode latch
  handoff_1 = shaper.step(target=1.2, prev_target=0.35, v_ego=12.0, v_cruise=20.0, personality=P.standard,
                          standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert handoff_1 == pytest.approx(0.35 + STANDARD_PROFILE.snap_up * DT_MDL ** 2)

  # Malformed edge inputs (negative v_ego, NaN lat_accel, NaN prev_target, NaN target) never crash
  edge = CrvSmoothLaunch(_cp(), DT_MDL)
  assert edge.step(target=1.0, prev_target=float("nan"), v_ego=-0.01, v_cruise=15.0, personality=P.standard,
                   standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False,
                   lat_accel=float("nan")) == pytest.approx(STANDARD_PROFILE.snap_up * DT_MDL ** 2)
  import math
  assert math.isnan(edge.step(target=float("nan"), prev_target=0.0, v_ego=10.0, v_cruise=15.0, personality=P.standard,
                              standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False))


def test_crv_follow_distance_cycles_and_resets_on_galaxy_personality_change(tmp_path):
  from openpilot.starpilot.longitudinal.crv_follow_distance import CrvFollowDistance, cycle_bar, read_bar

  store = str(tmp_path / "crv_follow_distance.json")
  cp = _cp()
  reader = CrvFollowDistance(cp, path=store)
  assert reader.enabled

  # Default matches Galaxy Standard (1 -> 1.45s)
  assert read_bar(1, path=store) == 1
  assert reader.follow_seconds(1) == pytest.approx(1.45)

  # Wheel Distance button cycles 1 -> 0 -> 2 -> 1 without touching personality
  assert cycle_bar(1, -1, path=store) == 0
  assert reader.bar(1) == 0 and reader.follow_seconds(1) == pytest.approx(1.25)
  assert cycle_bar(1, -1, path=store) == 2
  assert reader.bar(1) == 2 and reader.follow_seconds(1) == pytest.approx(1.75)
  assert cycle_bar(1, -1, path=store) == 1
  assert reader.bar(1) == 1 and reader.follow_seconds(1) == pytest.approx(1.45)

  # Changing Galaxy personality (Standard 1 -> Aggressive 0) adopts 0 (1.25s),
  # and cycling on the wheel then adjusts follow distance within Aggressive (0 -> 2)
  assert cycle_bar(1, -1, path=store) == 0  # stale wheel selection from Standard
  assert reader.bar(0) == 0 and reader.follow_seconds(0) == pytest.approx(1.25)
  assert cycle_bar(0, -1, path=store) == 2
  assert reader.bar(0) == 2 and reader.follow_seconds(0) == pytest.approx(1.75)

  # Non-CR-V cars stay disabled and follow personality directly
  other = CrvFollowDistance(_cp("HONDA_CIVIC_BOSCH", True), path=store)
  assert not other.enabled and other.bar(1) == 1 and other.follow_seconds(1) == pytest.approx(1.45)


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

  # Galaxy Standard (1): wheel Close (0 -> 1.25s) vs wheel Far (2 -> 1.75s) keep identical Standard behavior
  assert cycle_bar(1, -1, path=store) == 0
  p_close, out_close = run_launch(P.standard)
  assert cycle_bar(1, -1, path=store) == 2
  p_far, out_far = run_launch(P.standard)

  assert float(p_close.mpc.params[0, 4]) == pytest.approx(1.25)
  assert float(p_far.mpc.params[0, 4]) == pytest.approx(1.75)
  assert p_close.accel_boost.total_boost == 0.0 and p_far.accel_boost.total_boost == 0.0
  assert p_close.mpc._cached_cost_weights == p_far.mpc._cached_cost_weights
  assert out_close == pytest.approx(out_far, abs=1e-6)
  assert max(out_close) <= 1.05 + 1e-6

  # Switching Galaxy to Aggressive (0) enables native Aggressive behavior & adopts 1.25s default
  p_agg, out_agg = run_launch(P.aggressive)
  assert float(p_agg.mpc.params[0, 4]) == pytest.approx(1.25)
  assert p_agg.accel_boost.total_boost == pytest.approx(ACCEL_BOOST_INITIAL)
  assert p_agg.mpc._cached_cost_weights != p_close.mpc._cached_cost_weights
  assert 1.05 < max(out_agg) <= 1.30 + 1e-6

  # Wheel adjustment while Galaxy is Aggressive changes t_follow to 1.75s while staying Aggressive
  assert cycle_bar(0, -1, path=store) == 2
  p_agg_far, out_agg_far = run_launch(P.aggressive)
  assert float(p_agg_far.mpc.params[0, 4]) == pytest.approx(1.75)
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
