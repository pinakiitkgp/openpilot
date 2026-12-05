from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.longitudinal.crv_launch import (
  AGGRESSIVE_CAP_MPS2,
  ARM_SPEED_MPS,
  EXIT_SPEED_MPS,
  RAMP_JERK_AGGRESSIVE,
  RAMP_JERK_STANDARD,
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

  # First tick from standstill ramps smoothly at 0.75 / 0.90 m/s^3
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

  # Peak at 3 m/s (~6.7 mph) caps at 1.15 (Standard) and 1.30 (Aggressive)
  peak_std = shaper_std.step(target=2.0, prev_target=1.9, v_ego=3.0, v_cruise=18.0, personality=P.standard,
                             standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  peak_agg = shaper_agg.step(target=2.0, prev_target=1.9, v_ego=3.0, v_cruise=18.0, personality=P.aggressive,
                             standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert peak_std == pytest.approx(STANDARD_CAP_MPS2[1])
  assert peak_agg == pytest.approx(AGGRESSIVE_CAP_MPS2[1])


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

  # Within EXIT_CRUISE_MARGIN_MPS of v_cruise (0.5 < 0.8) exits launch_active cleanly
  assert shaper.step(target=1.5, prev_target=1.4, v_ego=17.5, v_cruise=18.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 1.5
  assert not shaper.launch_active

  # Re-arm from standstill and exit at EXIT_SPEED_MPS even with high v_cruise
  shaper.step(target=0.5, prev_target=0.0, v_ego=0.0, v_cruise=30.0, personality=P.standard,
              standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert shaper.launch_active
  assert shaper.step(target=1.5, prev_target=1.4, v_ego=EXIT_SPEED_MPS, v_cruise=30.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False) == 1.5
  assert not shaper.launch_active

  # Gas press disarms launch
  shaper.step(target=0.5, prev_target=0.0, v_ego=0.0, v_cruise=18.0, personality=P.standard,
              standstill=True, should_stop=False, reset_state=False, gas_pressed=False, brake_pressed=False)
  assert shaper.launch_active
  assert shaper.step(target=1.8, prev_target=0.0, v_ego=4.0, v_cruise=18.0, personality=P.standard,
                     standstill=False, should_stop=False, reset_state=False, gas_pressed=True, brake_pressed=False) == 1.8
  assert not shaper.launch_active


def test_accel_boost_initial_aggressive_boost_flag():
  from openpilot.selfdrive.controls.lib.accel_boost import ACCEL_BOOST_INITIAL, AccelBoost
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import Frame

  sm = Frame()
  sm['selfdriveState'].enabled = True
  sm['selfdriveState'].personality = P.aggressive
  sm['carState'].vEgo = 15.0

  default_boost = AccelBoost()
  default_boost.update(sm, 0.5, 1.0, 1.0)
  assert default_boost.total_boost == pytest.approx(ACCEL_BOOST_INITIAL)

  disabled_boost = AccelBoost(initial_aggressive_boost=False)
  disabled_boost.update(sm, 0.5, 1.0, 1.0)
  assert disabled_boost.total_boost == 0.0


def test_crv_5g_planner_personality_controls_follow_distance_only():
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

  cp = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)

  def run_launch_trajectory(personality):
    planner = LongitudinalPlanner(cp)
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

  p_agg, out_agg = run_launch_trajectory(P.aggressive)
  p_std, out_std = run_launch_trajectory(P.standard)
  p_rel, _ = run_launch_trajectory(P.relaxed)

  assert float(p_agg.mpc.params[0, 4]) == pytest.approx(1.25)
  assert float(p_std.mpc.params[0, 4]) == pytest.approx(1.45)
  assert float(p_rel.mpc.params[0, 4]) == pytest.approx(1.75)

  assert p_agg.accel_boost.total_boost == 0.0
  assert p_agg.mpc._cached_cost_weights == p_std.mpc._cached_cost_weights
  assert out_agg == pytest.approx(out_std, abs=1e-6)
  assert max(out_agg) <= 1.15 + 1e-6


def test_crv_5g_follow_distance_alert_text():
  from opendbc.car import gen_empty_fingerprint, structs
  from opendbc.car.honda.interface import CarInterface
  from opendbc.car.honda.values import CAR
  from openpilot.selfdrive.selfdrived.events import personality_changed_alert
  from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import Frame

  cp_crv = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], True, False, False)
  cp_civic = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)
  cs = structs.CarState().as_reader()
  sm = Frame()

  assert personality_changed_alert(cp_crv, cs, sm, False, 0, P.aggressive).alert_text_1 == "Follow Distance: Close (1.25s)"
  assert personality_changed_alert(cp_crv, cs, sm, False, 0, "aggressive").alert_text_1 == "Follow Distance: Close (1.25s)"
  assert personality_changed_alert(cp_crv, cs, sm, False, 0, P.standard).alert_text_1 == "Follow Distance: Medium (1.45s)"
  assert personality_changed_alert(cp_crv, cs, sm, False, 0, "standard").alert_text_1 == "Follow Distance: Medium (1.45s)"
  assert personality_changed_alert(cp_crv, cs, sm, False, 0, P.relaxed).alert_text_1 == "Follow Distance: Far (1.75s)"
  assert personality_changed_alert(cp_crv, cs, sm, False, 0, "relaxed").alert_text_1 == "Follow Distance: Far (1.75s)"
  assert personality_changed_alert(cp_civic, cs, sm, False, 0, "aggressive").alert_text_1 == "Driving Personality: Aggressive"
