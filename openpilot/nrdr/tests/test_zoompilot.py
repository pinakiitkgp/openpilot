"""CR-V startup and planner integration for Zoompilot develop 79413326."""
import json
import math
from unittest.mock import Mock

import pytest

from opendbc.car.honda import pbm_long
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.tests.test_angleptm import interface
from opendbc.car.honda.values import CAR, HondaFlags
from opendbc.car.structs import car
from openpilot.cereal import custom, log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.nrdr.tests.test_staging_set_speed import STAGING, open_road, staging
from openpilot.selfdrive.car.card import make_cruise_helper
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner as SunnyPlanner
from openpilot.selfdrive.controls.plannerd import make_longitudinal_planner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_set_speed.controller import PARAM
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode as SpeedLimitMode
from openpilot.zoompilot.cruise import ZoompilotCruiseHelper
from openpilot.zoompilot.longitudinal_planner import LongitudinalPlanner
from openpilot.zoompilot.smart_cruise_control.map_controller import SmartCruiseControlMap
from openpilot.zoompilot.smart_cruise_control.vision_controller import SmartCruiseControlVision

ZOOM = "PbmZoompilotSetSpeedAssist"


@pytest.fixture
def params(tmp_path):
  p = Params(str(tmp_path))
  assert p.get_default_value(ZOOM) is True and p.get_default_value("CurveSpeedProfile") == 1
  p.put_bool(ZOOM, True, block=True)
  p.put_bool(STAGING, False, block=True)
  p.put_bool(PARAM, False, block=True)
  return p


def zoom(params, radar=False):
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": int(Mode.ZOOMPILOT), "PbmRadar": radar})
  pl = make_longitudinal_planner(ci.CP.as_reader(), convert_to_capnp(ci.CP_SP))
  assert type(pl) is LongitudinalPlanner
  pl.e2e_set_speed.params = pl.scc.vision.params = pl.scc.map.params = params
  return pl


@pytest.mark.parametrize("radar", [False, True])
def test_zoom_planner_keeps_honda_actuation_and_clears_stale_modes(radar):
  ci = interface(long=True)
  cp, sp = ci.CP, convert_to_capnp(ci.CP_SP)
  delay, safety = cp.longitudinalActuatorDelay, cp.safetyConfigs[-1].safetyParam
  pbm_long.configure(cp, {"PbmLongMode": 4, "PbmRadar": radar, "PbmAccOnly": True, "PbmCurve": True, "PbmEcon": True})
  assert pbm_long.zoompilot_enabled(cp) and not pbm_long.enabled(cp)
  assert not cp.flags & (HondaFlags.PBM_ACC_ONLY | HondaFlags.PBM_CURVE | HondaFlags.PBM_ECON | HondaFlags.MVL_LONGITUDINAL)
  assert cp.flags & HondaFlags.MEPS_ANGLE_MODE
  assert cp.radarUnavailable != radar
  assert cp.longitudinalActuatorDelay == delay and cp.safetyConfigs[-1].safetyParam == safety
  assert CarInterface(cp, ci.CP_SP).CC.pbm_controller is None
  assert type(make_cruise_helper(cp, sp)) is ZoompilotCruiseHelper
  assert type(make_longitudinal_planner(cp, sp)) is LongitudinalPlanner
  pbm_long.configure(cp, {"PbmLongMode": 0})
  assert not pbm_long.zoompilot_enabled(cp)
  assert type(make_cruise_helper(cp, sp)) is VCruiseHelper
  assert type(make_longitudinal_planner(cp, sp)) is SunnyPlanner


@pytest.mark.parametrize("car_name,long", [(CAR.HONDA_CRV_5G, False), (CAR.HONDA_CIVIC_BOSCH, True)])
def test_zoom_never_takes_over_factory_acc_or_other_cars(car_name, long):
  ci = interface(car=car_name, long=long)
  cp, sp = ci.CP, convert_to_capnp(ci.CP_SP)
  pbm_long.configure(cp, {"PbmLongMode": 4})
  assert not pbm_long.zoompilot_enabled(cp)
  assert type(make_cruise_helper(cp, sp)) is VCruiseHelper
  assert type(make_longitudinal_planner(cp, sp)) is SunnyPlanner


def test_zoom_switch_is_independent_and_boost_is_warm(params):
  pl = zoom(params)
  sm = open_road()
  sm['controlsState'].longControlState = 'off'
  pl.update(sm)
  sm['controlsState'].longControlState = 'pid'
  for _ in range(50):
    pl.update(sm)
  assert pl.e2e_set_speed.enabled and pl.e2e_set_speed.lift > 0.
  assert pl.accel_boost.bias_filter.x > 0.
  saved = staging(params)
  saved.update(sm)
  assert not saved.e2e_set_speed.enabled
  params.put_bool(ZOOM, False, block=True)
  params.put_bool(STAGING, True, block=True)
  params.put_bool(PARAM, True, block=True)
  pl.e2e_set_speed.frame = -1
  pl.update(sm)
  assert not pl.e2e_set_speed.enabled
  assert pl.output_a_target == pytest.approx(pl.accel_boost.bias_filter.x + pl.e2e_set_speed.lift)


def test_zoom_slow_model_radar_launch_keeps_upstream_hold_order(params):
  pl = zoom(params, radar=True)
  sm = open_road()
  control = LongControl(pl.CP, pl.CP_SP)
  cs, md, lead = sm['carState'], sm['modelV2'], sm['radarState'].leadOne
  cs.vEgo = cs.aEgo = 0.
  cs.vCruise = cs.vCruiseCluster = 28.8
  cs.standstill = True
  md.position.t = list(ModelConstants.T_IDXS)
  md.position.x = [.06 * t**2 for t in md.position.t]
  md.velocity.x = [.12 * t for t in md.position.t]
  lead.present, lead.radar, lead.modelProb, lead.aLeadTau = True, True, .96, 1.5
  for i in range(27):
    sm['controlsState'].longControlState = 'off' if i == 0 else 'stopping' if pl.output_should_stop else 'pid'
    md.action.shouldStop = i < 24
    vel = 0. if i < 24 else 2.1
    lead.vLead = lead.vLeadK = lead.vRel = vel
    lead.dRel = 8. + vel * (i - 24) * DT_MDL
    pl.update(sm)
    assert pl.output_should_stop == (i < 25)
    limits = CarInterface.get_pid_accel_limits(pl.CP, pl.CP_SP, cs.vEgo, cs.vCruise / 3.6)
    command = control.update(True, cs, pl.output_a_target, pl.output_should_stop, limits)
    if pl.output_should_stop:
      assert control.long_control_state == LongCtrlState.stopping and command <= 0.
    else:
      assert control.long_control_state == LongCtrlState.pid
    assert pl.e2e_set_speed.lift == pytest.approx(max(i - 23, 0) * .03)
    assert pl.mpc.solution_status == 0


@pytest.mark.parametrize("event", ["gas", "brake", "override", "curve"])
def test_zoom_uses_upstream_control_state_and_curve_fade(params, event):
  pl = zoom(params)
  sm = open_road()
  cs, md = sm['carState'], sm['modelV2']
  cs.vEgo, cs.vCruise, cs.vCruiseCluster = 20., 100.8, 100.8
  md.velocity.x = [20.] * 33
  for i in range(51):
    sm['controlsState'].longControlState = 'off' if i == 0 else 'pid'
    if i == 50:
      cs.gasPressed, cs.brakePressed = event == "gas", event == "brake"
      sm['carControl'].cruiseControl.override = event == "override"
      if event == "curve":
        md.orientationRate.z = [.3] * 33
    pl.update(sm)
  # Only the planner is running here. The car's control state has not yet switched off.
  assert pl.output_a_target == pytest.approx(.49)
  control = LongControl(pl.CP, pl.CP_SP)
  assert control.update(False, cs, pl.output_a_target, False, (-3.5, 2.)) == 0.
  sm['controlsState'].longControlState = 'off'
  pl.update(sm)
  assert pl.e2e_set_speed.lift == 0.


def test_zoom_scc_budget_and_plan_telemetry(params):
  params.put_bool("SmartCruiseControlVision", True, block=True)
  pl = zoom(params)
  assert type(pl.scc.vision) is SmartCruiseControlVision and type(pl.scc.map) is SmartCruiseControlMap
  sm = open_road()
  cs, md = sm['carState'], sm['modelV2']
  cs.vEgo, cs.vCruise, cs.vCruiseCluster = 18., 93.6, 93.6
  md.velocity.x = [18.] * 33
  md.position.t = list(ModelConstants.T_IDXS)
  for i in range(120):
    sm['controlsState'].longControlState = 'off' if i == 0 else 'pid'
    rate = .001 if i < 70 else .16
    md.position.x = [18. / rate * math.sin(t * rate) for t in md.position.t]
    md.position.y = [18. / rate * (1. - math.cos(t * rate)) for t in md.position.t]
    md.orientationRate.z = [rate] * 33
    sm['controlsState'].curvature = rate / 18.
    pl.update(sm)
  assert pl.output_a_target == pytest.approx(-1.2)
  pm = Mock()
  pl.publish(sm, pm)
  assert [c.args[0] for c in pm.send.call_args_list] == ['longitudinalPlan', 'longitudinalPlanSP']
  with log.Event.from_bytes(pm.send.call_args.args[1].to_bytes()) as event:
    zp = event.longitudinalPlanSP.zoompilot
    assert 0. < zp.sccVAheadMin < 18.
    assert zp.stockGapTFollow == zp.stockGapRoom == zp.radarStopRoom == 0.
    assert zp.e2eSetSpeed.boost == pytest.approx(pl.e2e_set_speed.lift)


@pytest.mark.parametrize("profile,scale", [(0, .85), (1, 1.), (2, 1.1)])
def test_zoom_map_confirms_and_releases_on_lost_fix(params, profile, scale):
  params.put_bool("SmartCruiseControlMap", True, block=True)
  params.put("CurveSpeedProfile", profile, block=True)
  params.put("MapTargetVelocities", json.dumps([
    {"latitude": 0., "longitude": 0., "velocity": 30.},
    {"latitude": .0018, "longitude": 0., "velocity": 15.},
  ]), block=True)
  pl = zoom(params)
  pl.scc.map.mem_params = params
  sm = open_road()
  gps = pl.scc.map.gps_location_service
  cs = sm['carState']
  cs.vEgo, cs.vCruise, cs.vCruiseCluster = 25., 118.8, 118.8
  sm['modelV2'].velocity.x = [25.] * 33
  for i in range(135):
    sm['controlsState'].longControlState = 'off' if i == 0 else 'pid'
    sm.logMonoTime['modelV2'] = int(i * DT_MDL * 1e9)
    sm[gps].hasFix = i < 65
    if sm[gps].hasFix:
      sm.logMonoTime[gps] = sm.logMonoTime['modelV2']
    pl.update(sm)
    if i in (25, 134):
      assert pl.output_v_target == pytest.approx(33.)
    if i in (60, 70):
      assert pl.output_v_target == pytest.approx(15. * math.sqrt(scale))


def test_zoom_speed_limit_session_reaches_planner(params):
  pl = zoom(params)
  h = make_cruise_helper(pl.CP, pl.CP_SP)
  params.put("SpeedLimitMode", int(SpeedLimitMode.assist), block=True)
  h.cruise_arbiter.read_params(params)
  plan = custom.LongitudinalPlanSP()
  plan.speedLimit.resolver.speedLimit = plan.speedLimit.resolver.speedLimitFinalLast = 15.
  plan.speedLimit.resolver.speedLimitLastValid = True
  h.update_speed_limit_assist(True, plan)
  cs = car.CarState(cruiseState={"available": True})
  h.v_cruise_kph = h.v_cruise_cluster_kph = 100.
  for _ in range(180):
    h.update_v_cruise(cs, True, True)
  assert h.cruise_arbiter.prompting
  for pressed in (True, False):
    cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=pressed)]
    h.update_v_cruise(cs, True, True)
  assert h.cruise_arbiter.session_active and h.v_cruise_kph == 100.
  sm = open_road()
  h.cruise_arbiter.fill_msg(sm['carStateSP'])
  pl.update(sm)
  assert pl.sla.is_active and pl.output_v_target == pytest.approx(15.)
