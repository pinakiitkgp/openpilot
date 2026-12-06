from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.longitudinal.crv_launch import (
  AGGRESSIVE_CAP_MPS2,
  ARM_SPEED_MPS,
  EXIT_SPEED_MPS,
  LAUNCH_BP_MPS,
  RAMP_JERK_AGGRESSIVE,
  RAMP_JERK_CRUISE,
  RAMP_JERK_HANDOFF,
  RAMP_JERK_STANDARD,
  STANDARD_BP_MPS,
  STANDARD_CAP_MPS2,
  CrvSmoothLaunch,
  eligible,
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


def test_standstill_launch_ramps_smoothly_and_caps_by_personality():
  shaper_std = CrvSmoothLaunch(_cp(), DT_MDL)
  shaper_agg = CrvSmoothLaunch(_cp(), DT_MDL)

  # First tick from standstill ramps smoothly at 0.65 / 0.90 m/s^3
  out_std_1 = shaper_std.step(target=1.8, prev_target=0.0, v_ego=0.0, v_cruise=18.0, personality=P.standard,
                              standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  out_agg_1 = shaper_agg.step(target=1.8, prev_target=0.0, v_ego=0.0, v_cruise=18.0, personality=P.aggressive,
                              standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert out_std_1 == pytest.approx(RAMP_JERK_STANDARD * DT_MDL)
  assert out_agg_1 == pytest.approx(RAMP_JERK_AGGRESSIVE * DT_MDL)

  # Standstill headroom stays >= 1.05 once ramped at v=0 (enough for brake-hold breakaway)
  prev = 0.0
  for _ in range(40):
    prev = shaper_std.step(target=2.0, prev_target=prev, v_ego=0.0, v_cruise=18.0, personality=P.standard,
                           standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert prev == pytest.approx(STANDARD_CAP_MPS2[0]) and prev >= 1.05

  # Caps at 1.5 m/s (~3.4 mph) and 14.0 m/s (~31.3 mph) split by personality
  cap_std_15 = shaper_std.step(target=2.0, prev_target=1.9, v_ego=1.5, v_cruise=18.0, personality=P.standard,
                               standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  cap_agg_15 = shaper_agg.step(target=2.0, prev_target=1.9, v_ego=1.5, v_cruise=18.0, personality=P.aggressive,
                               standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert cap_std_15 == pytest.approx(STANDARD_CAP_MPS2[1]) and cap_std_15 == pytest.approx(1.00)
  assert cap_agg_15 == pytest.approx(AGGRESSIVE_CAP_MPS2[1]) and cap_agg_15 == pytest.approx(1.30)

  cap_std_14 = shaper_std.step(target=2.0, prev_target=1.9, v_ego=14.0, v_cruise=25.0, personality=P.standard,
                               standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  cap_agg_14 = shaper_agg.step(target=2.0, prev_target=1.9, v_ego=14.0, v_cruise=25.0, personality=P.aggressive,
                               standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert cap_std_14 == pytest.approx(0.65)
  assert cap_agg_14 == pytest.approx(float(np.interp(14.0, LAUNCH_BP_MPS, AGGRESSIVE_CAP_MPS2)))


def test_braking_stopping_override_and_exits():
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  # Rolling stop (< 2.5 m/s) arms launch
  assert shaper.step(target=1.6, prev_target=0.0, v_ego=ARM_SPEED_MPS - 0.1, v_cruise=18.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) < 1.0
  assert shaper.launch_active

  # Negative targets (braking) pass through completely untouched even while launch_active
  assert shaper.step(target=-1.75, prev_target=0.0, v_ego=5.0, v_cruise=18.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == -1.75

  # Approaching set speed tapers cap gently while outside EXIT_CRUISE_MARGIN_MPS (0.8 m/s)
  near_set = shaper.step(target=1.2, prev_target=1.0, v_ego=17.0, v_cruise=18.0, personality=P.standard,
                         standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert near_set == pytest.approx(0.45, abs=0.01)

  # Within EXIT_CRUISE_MARGIN_MPS of v_cruise (0.5 < 0.8) exits launch_active cleanly:
  # steady-cruise positive target passes through, while large Standard target caps at 0.65 and Aggressive is uncapped
  assert shaper.step(target=0.35, prev_target=0.35, v_ego=17.5, v_cruise=18.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 0.35
  assert not shaper.launch_active
  assert shaper.step(target=1.5, prev_target=1.4, v_ego=17.5, v_cruise=18.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == pytest.approx(0.65)
  assert shaper.step(target=1.5, prev_target=1.4, v_ego=17.5, v_cruise=18.0, personality=P.aggressive,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 1.5

  # Re-arm from standstill and exit launch_active at EXIT_SPEED_MPS even with high v_cruise:
  # Standard smoothly transitions onto calm 0.65 m/s^2 cap with no step, Aggressive becomes uncapped
  shaper.step(target=0.5, prev_target=0.0, v_ego=0.0, v_cruise=30.0, personality=P.standard,
              standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert shaper.launch_active
  assert shaper.step(target=1.5, prev_target=1.4, v_ego=EXIT_SPEED_MPS, v_cruise=30.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == pytest.approx(0.65)
  assert not shaper.launch_active
  assert shaper.step(target=1.5, prev_target=1.4, v_ego=EXIT_SPEED_MPS, v_cruise=30.0, personality=P.aggressive,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 1.5

  # Gas press disarms launch
  shaper.step(target=0.5, prev_target=0.0, v_ego=0.0, v_cruise=18.0, personality=P.standard,
              standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert shaper.launch_active
  assert shaper.step(target=1.8, prev_target=0.0, v_ego=4.0, v_cruise=18.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=True, brake_pressed=False) == 1.8
  assert not shaper.launch_active


def test_post_gas_release_handoff_and_standard_mid_speed_cap():
  # Simulate 00000054 seg 4 left turn: gas override up to ~23.3 mph (10.4 m/s), v_cruise = 40 mph (17.9 m/s)
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  assert shaper.step(target=1.0, prev_target=0.5, v_ego=10.4, v_cruise=17.9, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=True, brake_pressed=False) == 1.0
  assert not shaper.launch_active and not shaper.handoff_active

  # First frame after gas release arms handoff_active and ramps smoothly from prev_target at RAMP_JERK_HANDOFF
  out1 = shaper.step(target=1.0, prev_target=0.50, v_ego=10.4, v_cruise=17.9, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert shaper.handoff_active
  assert out1 == pytest.approx(0.50 + RAMP_JERK_HANDOFF * DT_MDL)

  # Negative target passes through untouched even while handoff_active
  assert shaper.step(target=-1.5, prev_target=out1, v_ego=11.0, v_cruise=17.9, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == -1.5

  # After ramping up across 12.5..15.0 m/s, Standard caps at 0.65 m/s^2 for calm mid-speed feel
  prev = out1
  for i in range(40):
    v = 12.5 + i * 0.06
    prev = shaper.step(target=1.0, prev_target=prev, v_ego=v, v_cruise=17.9, personality=P.standard,
                       standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert prev == pytest.approx(0.65, abs=0.01)

  # Rolling turn without prior gas press still obeys Standard mid-speed cap, while steady cruise passes through
  rolling = CrvSmoothLaunch(_cp(), DT_MDL)
  assert rolling.step(target=1.0, prev_target=0.85, v_ego=12.0, v_cruise=17.9, personality=P.standard,
                      standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) <= 0.70 + 1e-6
  assert rolling.step(target=0.35, prev_target=0.35, v_ego=17.9, v_cruise=17.9, personality=P.standard,
                      standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 0.35

  # Aggressive leaves post-gas release and mid-speed uncapped
  agg = CrvSmoothLaunch(_cp(), DT_MDL)
  assert agg.step(target=1.0, prev_target=0.50, v_ego=10.4, v_cruise=17.9, personality=P.aggressive,
                  standstill=False, should_stop=False, reset_state=False, gas_pressed=True, brake_pressed=False) == 1.0
  assert agg.step(target=1.0, prev_target=0.50, v_ego=10.4, v_cruise=17.9, personality=P.aggressive,
                  standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 1.0
  assert not agg.handoff_active


def test_standard_highway_cap_matches_stock_acc_up_to_90mph():
  from openpilot.selfdrive.controls.lib.longitudinal_planner import get_max_accel

  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  # Seamless across 13.5 m/s (30 mph) -> 25 m/s (56 mph) -> 40 m/s (89.5 mph), always <= stock ACC ceiling
  assert STANDARD_BP_MPS[-3:] == [13.5, 25.0, 40.0] and STANDARD_CAP_MPS2[-3:] == [0.65, 0.65, 0.55]
  assert shaper.step(target=1.5, prev_target=1.5, v_ego=22.5, v_cruise=42.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == pytest.approx(0.65)
  for v in (25.0, 31.3, 40.0, 42.0):
    out = shaper.step(target=1.5, prev_target=1.5, v_ego=v, v_cruise=42.0, personality=P.standard,
                      standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
    assert out == pytest.approx(float(np.interp(v, STANDARD_BP_MPS, STANDARD_CAP_MPS2)), abs=1e-6)
    assert out <= float(get_max_accel(v)) + 1e-6
    assert shaper.step(target=1.5, prev_target=1.5, v_ego=v, v_cruise=42.0, personality=P.aggressive,
                       standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 1.5

  # Highway steady cruise and braking pass through untouched even at v_ego == v_cruise
  assert shaper.step(target=0.45, prev_target=0.45, v_ego=31.3, v_cruise=31.3, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 0.45
  assert shaper.step(target=-1.2, prev_target=0.0, v_ego=31.3, v_cruise=35.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == -1.2

  # Highway gas-release handoff (e.g. 63 mph accelerating toward 75 mph) ramps smoothly at RAMP_JERK_CRUISE
  hw = CrvSmoothLaunch(_cp(), DT_MDL)
  assert hw.step(target=1.0, prev_target=0.40, v_ego=28.0, v_cruise=33.5, personality=P.standard,
                 standstill=False, should_stop=False, reset_state=False, gas_pressed=True, brake_pressed=False) == 1.0
  hw_out = hw.step(target=1.0, prev_target=0.40, v_ego=28.0, v_cruise=33.5, personality=P.standard,
                   standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert hw.handoff_active and hw_out == pytest.approx(0.40 + RAMP_JERK_CRUISE * DT_MDL)


def test_standard_cruise_upward_jerk_limits_speed_nudge_above_30mph():
  shaper = CrvSmoothLaunch(_cp(), DT_MDL)
  # Simulate 00000058 speed recovery >30 mph (v_ego=15.5 m/s, v_cruise=20.1 m/s) when ExperimentalSpeedNudge jumps 0.20 -> 0.80
  prev = 0.20
  outs = []
  for _ in range(25):
    out = shaper.step(target=0.80, prev_target=prev, v_ego=15.5, v_cruise=20.1, personality=P.standard,
                      standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
    outs.append(out)
    prev = out

  assert outs[0] == pytest.approx(0.20 + RAMP_JERK_CRUISE * DT_MDL)
  assert all((b - a) <= RAMP_JERK_CRUISE * DT_MDL + 1e-6 for a, b in zip([0.20] + outs, outs, strict=False))
  assert outs[19] == pytest.approx(0.65, abs=1e-6)
  assert max(outs) <= 0.65 + 1e-6

  # Negative target (braking) still drops instantaneously without upward jerk delay
  assert shaper.step(target=-0.18, prev_target=outs[-1], v_ego=15.5, v_cruise=20.1, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == -0.18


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

  def run_launch(personality):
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
