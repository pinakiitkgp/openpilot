"""Honda ATM f182881d curve behavior in the Staging planner, with the native longitudinal MPC."""
from unittest.mock import patch

import pytest

from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.tests.test_angleptm import interface
from opendbc.car.honda.values import CAR
from openpilot.common.params import Params
from openpilot.nrdr.tests.test_pbm_advanced import planned
from openpilot.nrdr.tests.test_staging_set_speed import STAGING, open_road, staging
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib import longitudinal_planner as planner
from openpilot.selfdrive.controls.plannerd import make_longitudinal_planner
from openpilot.sunnypilot.selfdrive.controls.lib import curve_braking_assist as cba
from openpilot.sunnypilot.selfdrive.controls.lib.curve_braking_assist_preferences import (
  COMFORT_KEY, KEY, STOCK_CURVE_SLOWDOWN_KEY, CurveBrakingAssistPreferences,
)
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import NoCurveSpeed


@pytest.fixture
def params(tmp_path, monkeypatch):
  settings = Params(str(tmp_path))
  monkeypatch.setattr(cba, "Params", lambda: settings)
  monkeypatch.setattr(planner, "REPLAY", False)
  return settings


def step(pl, sm, *, delay=50_000_000, repeat=False, age=0):
  sm.logMonoTime['modelV2'] += delay
  stamp = sm.logMonoTime['modelV2']
  if not repeat:
    sm['modelV2'].timestampEof = stamp + 2_000_000_000
  with patch.object(planner, "monotonic_ns", return_value=stamp + age):
    pl.update(sm)
  assert pl.mpc.solution_status == 0


def bend(speed=12., yaw=.36, accel=0.):
  sm = open_road()
  md = sm['modelV2']
  md.velocity.x = [speed] * 33
  md.orientationRate.z = [yaw] * 33
  md.action.desiredAcceleration = accel
  return sm


def test_staging_defaults_and_independent_stock_offset(params):
  assert params.get_default_value(KEY) is False
  assert params.get_default_value(STOCK_CURVE_SLOWDOWN_KEY) is True
  assert params.get_default_value(COMFORT_KEY) == 25
  prefs = CurveBrakingAssistPreferences(params)
  assert prefs.comfort() == 2.5
  for value, target in ((12, 1.5), (22, 2.2), (38, 3.2)):
    params.put(COMFORT_KEY, value, block=True)
    assert prefs.comfort() == target

  for stock in (True, False):
    if not stock:
      params.put_bool(STOCK_CURVE_SLOWDOWN_KEY, False, block=True)
    pl, sm = staging(params), bend(accel=-.2)
    for _ in range(25):
      step(pl, sm)
    assert not pl.curve_braking_assist.enabled
    assert pl.curve_speed.accel_offset == (-.5 if stock else 0.)
    assert pl.output_a_target == pytest.approx(-.7 if stock else -.2)


def test_only_eligible_staging_instantiates_cba(params):
  params.put_bool(KEY, True, block=True)
  for mode in Mode:
    pl = planned(mode)
    assert isinstance(getattr(pl, "curve_braking_assist", None), cba.CurveBrakingAssist) == (mode == Mode.STAGING)
  for car, long in ((CAR.HONDA_CRV_5G, False), (CAR.HONDA_CIVIC_BOSCH, True)):
    ci = interface(car=car, long=long)
    pl = make_longitudinal_planner(ci.CP, convert_to_capnp(ci.CP_SP))
    assert pl.curve_braking_assist is None


@pytest.mark.parametrize("ssa", [False, True])
@pytest.mark.parametrize("speed,yaw,model", [(14., .224, 0.), (12., .25, -1.5)])
def test_confirmation_hands_off_stock_even_when_no_extra_braking_needed(params, ssa, speed, yaw, model):
  # Comfortable at actual speed, or the model already asks for more braking than geometry requires.
  params.put_bool(KEY, True, block=True)
  params.put_bool(STAGING, ssa, block=True)
  pl, sm = staging(params), bend(speed, yaw, model)
  for expected in (-.025, -.05, 0., 0.):
    step(pl, sm)
    assert pl.curve_speed.accel_offset == expected
    assert pl.curve_braking_assist.curve_sustained == (expected == 0.)
    assert not pl.curve_braking_assist_active
    assert pl.output_a_target == pytest.approx(model + expected)
    assert pl.e2e_set_speed.lift == pl.accel_boost.bias_filter.x == 0.


@pytest.mark.parametrize("ssa", [False, True])
def test_upcoming_curve_and_release_with_no_stock_trigger(params, ssa):
  params.put_bool(KEY, True, block=True)
  params.put_bool(STAGING, ssa, block=True)
  pl, sm = staging(params, radar=True), open_road()
  for _ in range(25):
    step(pl, sm)
  assert pl.output_a_target > 0.
  md = sm['modelV2']
  for i, sharp in enumerate((True, False, True, False, True)):
    # A bend after the six-second stock forecast still enters CBA's geometry.
    md.orientationRate.z = [.36 if sharp and t >= 6.5 else .001 for t in md.position.t]
    step(pl, sm)
    assert pl.curve_speed.accel_offset == 0.
    assert pl.curve_braking_assist_active == (i == 4)
  assert pl.output_a_target == pytest.approx(-.06)
  assert pl.e2e_set_speed.lift == pl.accel_boost.bias_filter.x == 0.
  for _ in range(12):
    step(pl, sm)
  before = pl.curve_braking_assist.a_target
  assert before < -.25
  md.action.desiredAcceleration = -2.
  step(pl, sm)
  # The stronger model wins unchanged at the CBA boundary. With no stock trigger, both
  # Honda ATM and Staging allow the downstream boost filter to resume on this frame.
  assert not pl.curve_braking_assist_active and pl.curve_braking_assist.last_delta == 0.
  assert pl.output_a_target == pytest.approx(-2. if ssa else -2. + pl.accel_boost.bias_filter.x)
  md.action.desiredAcceleration = 0.
  md.orientationRate.z = [.001] * 33
  before = pl.curve_braking_assist.a_target
  step(pl, sm)
  assert pl.curve_braking_assist.a_target == pytest.approx(before + .125)
  for _ in range(15):
    step(pl, sm)
  assert not pl.curve_braking_assist.active


@pytest.mark.parametrize("reason", ["gas", "brake", "standstill", "force", "long", "disabled", "reset", "invalid", "stale"])
def test_resets_and_requires_fresh_confirmation(params, reason):
  params.put_bool(KEY, True, block=True)
  pl, sm = staging(params), bend()
  for _ in range(5):
    step(pl, sm)
  c = pl.curve_braking_assist
  assert c.active and c.curve_sustained
  sm['carState'].gasPressed = reason == "gas"
  sm['carState'].brakePressed = reason == "brake"
  sm['carState'].standstill = reason == "standstill"
  sm['controlsState'].forceDecel = reason == "force"
  sm['carControl'].longActive = reason != "long"
  sm['selfdriveState'].enabled = reason != "disabled"
  sm['controlsState'].longControlState = 'off' if reason == "reset" else 'pid'
  sm.valid['modelV2'] = reason != "invalid"
  step(pl, sm, age=300_000_001 if reason == "stale" else 0)
  assert not c.active and not c.curve_sustained and not c.entry_hits
  assert c.last_delta == 0.
  if reason in ("invalid", "stale"):
    assert c.frame_status == cba.CurveFrame.INVALID
    assert pl.curve_speed.accel_offset == pl.accel_boost.bias_filter.x == pl.e2e_set_speed.lift == 0.
  fresh = bend()
  fresh.logMonoTime['modelV2'] = sm.logMonoTime['modelV2'] + 350_000_000
  for i in range(3):
    step(pl, fresh)
    assert c.curve_sustained == (i == 2)


def test_camera_repeats_hold_both_ramps_and_gap_drops_confirmation(params):
  params.put_bool(KEY, True, block=True)
  pl, sm = staging(params), bend()
  c = pl.curve_braking_assist
  for i in range(4):
    step(pl, sm)
    before = (c.a_target, pl.curve_speed.accel_offset, list(c.entry_hits))
    step(pl, sm, repeat=True)
    assert c.frame_status == cba.CurveFrame.REPEAT
    assert (c.a_target, pl.curve_speed.accel_offset, list(c.entry_hits)) == before
    assert c.active == (i >= 2)
  for _ in range(6):
    step(pl, sm, repeat=True)
  assert c.frame_status == cba.CurveFrame.INVALID
  assert not c.active and pl.curve_speed.accel_offset == 0.
  for _ in range(4):
    step(pl, sm)
  assert c.active
  step(pl, sm, delay=301_000_000)
  assert not c.active and len(c.entry_hits) == 1
  assert pl.curve_speed.accel_offset == -.025


def test_scc_vision_still_owns_stock_offset_and_lower_cruise_limit(params):
  params.put_bool(KEY, True, block=True)
  pl, sm = staging(params), bend()
  with patch.object(pl.scc, 'update'), patch.object(planner.LongitudinalPlannerSP, 'update_targets', return_value=(8., 0.)):
    pl.scc.vision.enabled = True
    pl.v_desired_filter.x = 12.
    for _ in range(8):
      step(pl, sm)
      assert isinstance(pl.curve_speed, NoCurveSpeed)
      assert pl.curve_speed.accel_offset == 0.
      assert pl.output_a_target <= pl.a_cruise < 0.
    assert pl.curve_braking_assist_active
    step(pl, sm, repeat=True)
    assert pl.curve_braking_assist.frame_status == cba.CurveFrame.REPEAT
    pl.scc.vision.enabled = False
    step(pl, sm)
    assert isinstance(pl.curve_speed, planner.CurveSpeed)
    assert pl.curve_speed.accel_offset == 0.


def test_real_time_and_replay_use_different_clock_sources(params, monkeypatch):
  params.put_bool(KEY, True, block=True)
  pl, sm = staging(params), bend()
  step(pl, sm, age=500_000_000)
  assert pl.curve_braking_assist.frame_status == cba.CurveFrame.INVALID
  monkeypatch.setattr(planner, "REPLAY", True)
  for _ in range(3):
    step(pl, sm, age=500_000_000)
  assert pl.curve_braking_assist_active


def test_comfort_target_changes_braking_without_moving_the_confirmation_threshold(params):
  # At 12 m/s, k=.018/m implies 2.592 m/s². Tight enough to confirm, below the stock trigger.
  params.put_bool(KEY, True, block=True)
  pl, sm = staging(params), bend(yaw=.216)
  c = pl.curve_braking_assist
  for _ in range(8):
    step(pl, sm)
  assert c.curve_sustained and pl.curve_braking_assist_active and pl.output_a_target < 0.
  assert pl.curve_speed.accel_offset == 0.

  params.put(COMFORT_KEY, 32, block=True)
  c.poll(c._last_poll + 1.)
  for _ in range(5):
    step(pl, sm)
  assert c.comfort_lat == 3.2 and c.curve_sustained and not c.active
  params.put_bool(KEY, False, block=True)
  c.poll(c._last_poll + 1.)
  step(pl, sm)
  assert not c.enabled and not c.curve_sustained
