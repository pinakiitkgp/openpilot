"""CR-V Staging integration with the shared Zoompilot Set Speed Assist controller and native MPC."""
from unittest.mock import Mock, patch

import pytest

from opendbc.car.honda import pbm_long
from opendbc.car.honda.tests.test_angleptm import interface
from opendbc.car.honda.values import CAR
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.nrdr.tests.test_pbm_advanced import messages, planned
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.longitudinal_planner import CRV_STAGING_APPROACH_JERK_BP, LongitudinalPlanner
from openpilot.selfdrive.controls.plannerd import make_longitudinal_planner
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.approach import approach_accel
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.controller import E2ESetSpeedController, Inhibit, LAUNCH_RISE_JERK, PARAM, RISE_JERK

STAGING = "PbmStagingSetSpeedAssist"


def staging(params, radar=False):
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": 0, "PbmRadar": radar, "PbmAccOnly": True})
  planner = make_longitudinal_planner(ci.CP.as_reader(), convert_to_capnp(ci.CP_SP))
  assert type(planner) is LongitudinalPlanner
  assert type(planner.e2e_set_speed) is E2ESetSpeedController
  planner.e2e_set_speed.params = params
  return planner


def open_road():
  sm = messages()
  sm['carState'].canValid = True
  sm['carState'].canTimeout = False
  md = sm['modelV2']
  md.position.x = [14. * t for t in md.position.t]
  for lead in md.leadsV3:
    lead.prob = 0.
  return sm


@pytest.mark.parametrize("radar", [False, True])
def test_staging_opt_out_restores_original_boost_and_switches_are_independent(tmp_path, radar):
  params = Params(str(tmp_path))
  params.put_bool(STAGING, False, block=True)
  params.put_bool(PARAM, True, block=True)
  pl = staging(params, radar)
  ci = interface(long=True)
  reference = LongitudinalPlanner(pl.CP, convert_to_capnp(ci.CP_SP))
  sm = open_road()
  for i in range(100):
    sm['modelV2'].action.desiredAcceleration = 0. if i < 50 else -.25
    sm['carState'].vCruise = 72. if i < 65 else 39.
    pl.update(sm)
    reference.update(sm)
    assert not pl.e2e_set_speed.enabled
    assert pl.output_a_target == reference.output_a_target
    assert pl.output_should_stop == reference.output_should_stop
    assert pl.mpc.source == reference.mpc.source
    if i == 40:
      assert pl.accel_boost.bias_filter.x > 0.

  params.put_bool(PARAM, False, block=True)
  params.put_bool(STAGING, True, block=True)
  for mode in (pbm_long.Mode.STANDARD, pbm_long.Mode.MVL, pbm_long.Mode.BOSCH_A):
    nrdr = planned(mode)
    nrdr.e2e_set_speed.params = params
    nrdr.update(open_road())
    assert not nrdr.e2e_set_speed.enabled


@pytest.mark.parametrize("car,long", [(CAR.HONDA_CRV_5G, False), (CAR.HONDA_CIVIC_BOSCH, True)])
def test_no_assist_for_factory_acc_or_other_cars(car, long):
  ci = interface(car=car, long=long)
  pl = make_longitudinal_planner(ci.CP, convert_to_capnp(ci.CP_SP))
  assert pl.e2e_set_speed is None


@pytest.mark.parametrize("radar", [False, True])
def test_staging_keeps_boost_filters_current_and_switches_on_refresh(tmp_path, radar):
  params = Params(str(tmp_path))
  assert params.get_default_value(STAGING) is True
  assert params.get_default_value(PARAM) is False
  params.put_bool(STAGING, params.get_default_value(STAGING), block=True)
  pl = staging(params, radar)
  sm = open_road()
  assist = pl.e2e_set_speed
  reference = AccelBoost()
  for i in range(assist.params_frames):
    # Change the plan so both filters need the history preceding the switch.
    speed = 11. if 10 <= i < 20 else 14.
    sm['modelV2'].position.x = [speed * t for t in sm['modelV2'].position.t]
    reference.update(sm, 0., 0.)
    previous = pl.a_cruise
    pl.update(sm)
    assert pl.accel_boost.plan_ahead_filter.x == pytest.approx(reference.plan_ahead_filter.x)
    assert pl.accel_boost.bias_filter.x == pytest.approx(reference.bias_filter.x)
    assert assist.floor <= previous
    assert pl.output_a_target <= pl.a_cruise
    assert pl.output_a_target == pytest.approx(assist.lift)
  assert assist.lift > .3 and reference.bias_filter.x > .1

  # Zoompilot uses the boosted model request on the first off frame, during SSA fade-out.
  params.put_bool(STAGING, False, block=True)
  for i in range(assist.params_frames):
    boosted = reference.update(sm, 0., 0.)
    pl.update(sm)
    assert not assist.enabled
    if i == 0:
      assert assist.lift > 0.
    assert pl.output_a_target == pytest.approx(boosted + assist.lift)
  assert assist.lift == 0.

  params.put_bool(STAGING, True, block=True)
  pl.update(sm)
  assert assist.enabled and pl.accel_boost.bias_filter.x > .1
  assert pl.output_a_target == pytest.approx(assist.lift)


@pytest.mark.parametrize("event", ["stop", "brake", "gas", "override", "off", "inactive", "forced", "invalid", "curve", "timeout"])
def test_staging_inhibit_clears_lift(tmp_path, event):
  params = Params(str(tmp_path))
  params.put_bool(STAGING, True, block=True)
  pl = staging(params)
  sm = open_road()
  for _ in range(25):
    pl.update(sm)
  assert pl.e2e_set_speed.lift > 0.
  if event == "stop":
    sm['modelV2'].action.shouldStop = True
  elif event == "brake":
    sm['carState'].brakePressed = True
  elif event == "gas":
    sm['carState'].gasPressed = True
  elif event == "override":
    sm['carControl'].cruiseControl.override = True
  elif event == "off":
    sm['controlsState'].longControlState = 'off'
  elif event == "inactive":
    sm['carControl'].longActive = False
  elif event == "forced":
    sm['controlsState'].forceDecel = True
  elif event == "invalid":
    sm.all_checks.return_value = False
  elif event == "curve":
    sm['modelV2'].orientationRate.z = [.3] * 33
  elif event == "timeout":
    sm['carState'].canTimeout = True
  pl.update(sm)
  assert pl.e2e_set_speed.lift == 0.
  assert pl.output_a_target <= 0.
  if event == "curve":
    assert pl.accel_boost.bias_filter.x == 0.
    assert pl.output_a_target < 0.
  if event == "stop":
    assert pl.output_should_stop
    assert pl.e2e_set_speed.inhibit == Inhibit.none
    sm['modelV2'].action.shouldStop = False
    pl.update(sm)
    assert pl.output_should_stop and pl.e2e_set_speed.lift == 0.
    assert pl.e2e_set_speed.inhibit == Inhibit.none


@pytest.mark.parametrize("enabled", [False, True])
def test_staging_closing_lead(tmp_path, enabled):
  params = Params(str(tmp_path))
  params.put_bool(STAGING, enabled, block=True)
  pl = staging(params)
  sm = open_road()
  sm['controlsState'].longControlState = 'off'
  pl.update(sm)  # initialize the filtered speed before engagement
  sm['controlsState'].longControlState = 'pid'
  for _ in range(40):
    pl.update(sm)
  assert pl.output_a_target > 0.
  lead = sm['radarState'].leadOne
  lead.present, lead.radar, lead.dRel, lead.vLead, lead.vRel = True, True, 20., 6., -6.
  lead.aLeadTau = 1.5
  for _ in range(5):
    pl.update(sm)
    assert pl.mpc.solution_status == 0
    if enabled:
      assert pl.e2e_set_speed.lift == 0. and pl.output_a_target <= 0.
  assert pl.output_a_target < 0.


@pytest.mark.parametrize("radar", [False, True])
def test_staging_launch_respects_stop_and_uses_tracked_lead(tmp_path, radar):
  params = Params(str(tmp_path))
  params.put_bool(STAGING, True, block=True)
  pl = staging(params, radar)
  sm = open_road()
  cs, md = sm['carState'], sm['modelV2']
  cs.vEgo = cs.aEgo = 0.
  cs.standstill = True
  md.position.x = [0.06 * t**2 for t in md.position.t]
  md.velocity.x = [0.12 * t for t in md.position.t]
  lead = sm['radarState'].leadOne
  lead.present, lead.radar, lead.modelProb, lead.aLeadTau = True, radar, 0.96, 1.5
  lead.dRel = 8.
  lead.vLead = lead.vLeadK = lead.vRel = lead.aLeadK = 0.
  sm['controlsState'].longControlState = 'off'
  md.action.shouldStop = True
  pl.update(sm)

  # The lead moves before the stop clears. Raw camera confidence stays at zero.
  lead.vLead = lead.vLeadK = lead.vRel = 2.1
  for i in range(20):
    was_stopped = pl.output_should_stop
    sm['controlsState'].longControlState = 'stopping' if was_stopped else 'pid'
    md.action.shouldStop = i < 10
    md.action.desiredAcceleration = 0. if md.action.shouldStop else 0.12
    lead.dRel += lead.vRel * DT_MDL
    pl.update(sm)
    if md.action.shouldStop:
      assert pl.output_should_stop
    assert pl.e2e_set_speed.inhibit == Inhibit.none
    if pl.output_should_stop or not radar:
      assert pl.e2e_set_speed.lift == 0.
      assert pl.e2e_set_speed.e2e == md.action.desiredAcceleration
    elif was_stopped:
      assert pl.e2e_set_speed.lift == pytest.approx(LAUNCH_RISE_JERK * DT_MDL)
  assert not pl.output_should_stop
  assert (pl.e2e_set_speed.lift > 0.) == radar


def test_staging_lower_cruise_target_still_binds(tmp_path):
  params = Params(str(tmp_path))
  params.put_bool(STAGING, True, block=True)
  pl = staging(params)
  sm = open_road()
  sm['controlsState'].longControlState = 'off'
  pl.update(sm)
  sm['controlsState'].longControlState = 'pid'
  with patch('openpilot.selfdrive.controls.lib.longitudinal_planner.LongitudinalPlannerSP.update_targets', return_value=(10., 0.)):
    for _ in range(40):
      pl.update(sm)
    assert pl.e2e_set_speed.floor <= 0.
    assert pl.output_a_target <= pl.a_cruise < 0.


@pytest.mark.parametrize("personality", [log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard,
                                         log.LongitudinalPersonality.aggressive])
def test_crv_staging_keeps_gap_limit_and_personality_ceiling(personality):
  # At 14 m/s the change is largest. Check both ends of the approach curve there.
  for gap in (-1., 0., .05, 25.):
    upstream = approach_accel(14., 14. + gap, personality)
    assert approach_accel(14., 14. + gap, personality, jerk_bp=CRV_STAGING_APPROACH_JERK_BP) == upstream


@pytest.mark.parametrize("mode,key", [(pbm_long.Mode.STAGING, STAGING), (pbm_long.Mode.ZOOMPILOT, "PbmZoompilotSetSpeedAssist")])
def test_crv_recovers_from_30_to_35_mph(tmp_path, mode, key):
  # Exercise the calibrated range with a neutral model and a simple first-order actuator.
  params = Params(str(tmp_path))
  params.put_bool(key, True, block=True)
  pl = planned(mode)
  pl.e2e_set_speed.params = params
  sm = open_road()
  cs, md = sm['carState'], sm['modelV2']
  target = 35. * CV.MPH_TO_MS
  cs.vCruise = cs.vCruiseCluster = target * CV.MS_TO_KPH
  speed, accel, previous = 30. * CV.MPH_TO_MS, 0., 0.
  for i in range(round(15. / DT_MDL)):
    sm['controlsState'].longControlState = 'off' if i == 0 else 'pid'
    cs.vEgo, cs.aEgo = speed, accel
    md.velocity.x = [speed] * 33
    md.position.x = [speed * t for t in md.position.t]
    pl.update(sm)
    assert pl.output_a_target - previous <= RISE_JERK * DT_MDL + 1e-6
    previous = float(pl.output_a_target)
    accel += (previous - accel) * DT_MDL / 0.4
    speed += accel * DT_MDL
    assert speed <= target + .05
    if i >= round(7. / DT_MDL):
      assert speed >= target - CV.MPH_TO_MS
  assert speed == pytest.approx(target, abs=.05)


@pytest.mark.parametrize("mode", list(pbm_long.Mode))
@pytest.mark.parametrize("speed,upstream_jerk,crv_jerk", [
  (8., .1, .1), (11., .0675, .075625), (14., .035, .05125), (15., .035, .043125), (16., .035, .035), (20., .035, .035),
])
def test_zoompilot_approach_and_log_across_planners(tmp_path, mode, speed, upstream_jerk, crv_jerk):
  params = Params(str(tmp_path))
  key = {pbm_long.Mode.STAGING: STAGING, pbm_long.Mode.ZOOMPILOT: "PbmZoompilotSetSpeedAssist"}.get(mode, PARAM)
  params.put_bool(key, True, block=True)
  pl = staging(params) if mode == pbm_long.Mode.STAGING else planned(mode)
  pl.e2e_set_speed.params = params
  sm = open_road()
  sm['carState'].vEgo = speed
  sm['carState'].vCruise = sm['carState'].vCruiseCluster = (speed + 1.) * 3.6
  sm['modelV2'].velocity.x = [speed] * 33
  sm['modelV2'].position.x = [speed * t for t in sm['modelV2'].position.t]
  sm['controlsState'].longControlState = 'off'
  pl.update(sm)
  assert pl.e2e_set_speed.enabled and pl.e2e_set_speed.frame == 0
  sm['controlsState'].longControlState = 'pid'
  jerk = crv_jerk if mode in (pbm_long.Mode.STAGING, pbm_long.Mode.ZOOMPILOT) else upstream_jerk
  pace = (2. * jerk) ** .5  # 1 m/s short of the target, clear road, model requesting zero
  peak = 0.
  for _ in range(80):
    previous = pl.a_cruise
    pl.update(sm)
    # Staging's filtered speed can bring cruise below the approach pace while vEgo is held fixed.
    assert pl.e2e_set_speed.floor == pytest.approx(min(pace, previous), abs=1e-5)
    assert pl.output_a_target <= pl.a_cruise + 1e-6
    peak = max(peak, pl.output_a_target)
  assert pl.e2e_set_speed.frame == 80
  assert peak == pytest.approx(pace, abs=1e-5)
  expected = min(pace, previous)
  assert pl.output_a_target == pytest.approx(min(expected, pl.a_cruise), abs=1e-5)

  pm = Mock()
  pl.publish_longitudinal_plan_sp(sm, pm)
  assert pm.send.call_args.args[0] == 'longitudinalPlanSP'
  with log.Event.from_bytes(pm.send.call_args.args[1].to_bytes()) as event:
    report = event.longitudinalPlanSP.zoompilot.e2eSetSpeed
    assert report.inhibit == 'none'
    assert (report.gain, report.fade, report.planFade, report.launch) == (1., 1., 1., 0.)
    assert report.boost == pytest.approx(expected, abs=1e-5)
    assert report.floor == pytest.approx(expected, abs=1e-5)

  sm['carState'].brakePressed = True
  if mode == pbm_long.Mode.ZOOMPILOT:
    # Zoompilot reads disengagement via longControlState, without PBM's separate pedal reset.
    sm['controlsState'].longControlState = 'off'
  pl.update(sm)
  pl.publish_longitudinal_plan_sp(sm, pm)
  report = pm.send.call_args.args[1].longitudinalPlanSP.zoompilot.e2eSetSpeed
  assert report.inhibit == 'inactive' and report.boost == 0.
