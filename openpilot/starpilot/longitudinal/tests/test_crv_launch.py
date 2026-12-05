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
