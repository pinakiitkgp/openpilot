"""MVL Boston selection, planner, steering and calibration boundaries for PBM's CR-V."""

import pytest

from opendbc.car import structs
from opendbc.car.honda import pbm_long
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.tests.test_angleptm import interface
from openpilot.common.params import Params
from openpilot.nrdr.features.longitudinal import mvl_planner
from openpilot.nrdr.features.longitudinal.calibration import setup_pbm_learning
from openpilot.nrdr.features.mvl_lane_centering import MvlCentering
from openpilot.nrdr.tests.test_pbm_advanced import configured, messages, planned


@pytest.fixture
def params(tmp_path, monkeypatch):
  p = Params(str(tmp_path))
  for key in ('PbmMvlFork', 'PbmMvlLaneCenter'):
    assert not p.get_bool(key)
    p.put_bool(key, True, block=True)
  monkeypatch.setattr(mvl_planner, 'Params', lambda: p)
  return p


def road():
  sm = messages()
  cs = sm['carState']
  cs.canValid, cs.canTimeout = True, False
  md = sm['modelV2']
  md.position.x = [14. * t for t in md.position.t]
  md.position.yStd = [.1] * 33
  md.laneLineProbs = [0., .95, .95, 0.]
  md.laneLineStds = [0., .1, .1, 0.]
  for line, y in zip(md.init('laneLines', 4), (-4., -1.6, 2., 4.), strict=True):
    line.x = list(md.position.x)
    line.y = [y] * 33
  sm.valid['lateralManeuverPlan'] = False
  return sm


@pytest.mark.parametrize('mode', list(Mode))
def test_only_selected_mvl(mode, params):
  ci = configured(mode)
  ctrl = ci.CC.pbm_controller
  if ctrl is not None:
    setup_pbm_learning(ctrl, params)
  assert bool(getattr(ctrl, 'fork', False)) == (mode == Mode.MVL)
  assert (MvlCentering.create(ci.CP, params) is not None) == (mode == Mode.MVL)
  pl = planned(mode)
  assert bool(getattr(pl, 'fork', False)) == (mode == Mode.MVL)
  assert bool(getattr(pl.mpc, 'mvl_fork', False)) == (mode == Mode.MVL)
  assert MvlCentering.create(interface(long=False).CP, params) is None
  ci.CP.passive = True
  assert MvlCentering.create(ci.CP, params) is None


@pytest.mark.parametrize("personality,gap", [('aggressive', 1.25), ('standard', 1.45), ('relaxed', 1.45)])
@pytest.mark.parametrize("acc_only", [True, False])
def test_boston_native_lead_prediction(params, personality, gap, acc_only):
  sm = road()
  sm['selfdriveState'].personality = personality
  sm['modelV2'].leadsV3[0].a = [-1.] * 6
  lead = sm['radarState'].leadOne
  lead.present, lead.dRel, lead.vLead, lead.modelProb = True, 55., 13., .95
  pl = planned(Mode.MVL, acc_only)
  params.put_bool("PbmMvlFork", False, block=True)
  old = planned(Mode.MVL, acc_only)
  for planner in (pl, old):
    planner.update(sm)
    assert planner.mpc.solution_status == 0
  assert pl.mpc.params[0, 4] == pytest.approx(gap)
  assert old.mpc.params[0, 4] == pytest.approx(1.75 if personality == 'relaxed' else gap)
  assert pl.mpc.lead_xv_0[-1, 1] < old.mpc.lead_xv_0[-1, 1]
  sm.all_checks.return_value = False
  pl.update(sm)
  assert pl.mpc.lead_xv_0[-1, 1] == pytest.approx(13.)
  sm.all_checks.return_value = True
  sm['modelV2'].action.shouldStop = True
  sm['modelV2'].action.desiredAcceleration = -1.5
  pl.update(sm)
  assert pl.output_should_stop == (not acc_only)
  if not acc_only:
    assert pl.output_a_target <= -1.5


def test_boston_personality_boost_yields_to_assist_and_curve(params):
  sm = road()
  params.put_bool("PbmMvlBoost", True, block=True)
  pl = planned(Mode.MVL)
  for _ in range(40):
    pl.update(sm)
  assert pl.accel_boost.bias_filter.x > 0. and pl.sp_boost is None
  params.put_bool("ExperimentalModeSetSpeed", True, block=True)
  pl.e2e_set_speed.frame = -1
  for _ in range(30):
    pl.update(sm)
  assert pl.e2e_set_speed.lift > 0. and pl.accel_boost.bias_filter.x == 0.
  sm['modelV2'].orientationRate.z = [.3] * 33
  pl.update(sm)
  assert pl.e2e_set_speed.lift == 0. and pl.output_a_target < 0.


def test_fork_cruise_limits():
  cruise = mvl_planner.fork_cruise_accel
  table = mvl_planner.FORK_CRUISE_VALUES
  assert cruise(False, 30., 25., .8, .8, .05, table, False) == pytest.approx(.8)
  assert cruise(True, 30., 25., .8, .8, .05, table, False) == pytest.approx(.84)
  assert cruise(True, 0., 25., 1., -.3, .05, table, False) == pytest.approx(-.34)
  assert cruise(True, 0., 25., 0., -1., .05, table, True) == pytest.approx(-1.04)


def test_gas_records_and_offset_isolation(params):
  def load():
    ctrl = configured(Mode.MVL).CC.pbm_controller
    return ctrl, setup_pbm_learning(ctrl, params)

  ctrl, save = load()
  assert ctrl.fork and ctrl.steer_angles is None  # angle firmware has no normalized torque request
  sm = road()
  cs = type("State", (), {"out": sm['carState']})()
  cc = sm['carControl']
  cc.actuators.longControlState = 'pid'
  cs.out.aEgo = -.3
  ctrl.update(cc, cs, -.1)
  assert ctrl.gasalpha == 0.
  ctrl.update(cc, cs, 0.)
  assert ctrl.gasalpha > 0.
  save()
  params.get("PbmMvlForkFactors", block=True)
  assert load()[0].gasalpha == ctrl.gasalpha
  assert params.get('PbmMvlSteeringStats') is None
  params.put_bool("PbmMvlFork", False, block=True)
  legacy, _ = load()
  legacy.update(cc, cs, -.1)
  assert legacy.gasalpha > 0.
  params.put_bool("PbmMvlFork", True, block=True)
  params.put_bool("PbmResetMvlFork", True, block=True)
  assert load()[0].gasalpha == 0.
  params.put_bool("PbmMvlAdaptive", True, block=True)
  assert load()[0].adaptive.factors == [1., 1., 0.]


def test_torque_estimator_is_diagnostic_only(params):
  ci = interface(long=True, enabled=False)
  ci.CP.carVin = "1" * 17
  pbm_long.configure(ci.CP, {"PbmLongMode": 2})
  ci = CarInterface(ci.CP, ci.CP_SP)
  ci.update([])
  ctrl = ci.CC.pbm_controller
  save = setup_pbm_learning(ctrl, params)
  assert ci.CC.angle_sender is None and ctrl.steer_angles == [1.] * 12
  cs = ci.CS.out
  cs.canValid, cs.canTimeout, cs.vEgo, cs.steeringAngleDeg = True, False, 9., 7.
  cs.steerFaultTemporary = cs.steerFaultPermanent = cs.steeringPressed = False
  ci.CS.steer_control_active = True
  cc = structs.CarControl(latActive=True)
  cc.actuators.torque = .25
  ci.apply(cc.as_reader(), structs.CarControlSP(), 0)
  assert ctrl.steer_angles[3] == pytest.approx(1.001)
  assert sum(v != 1. for v in ctrl.steer_angles) == 1
  cs.steeringPressed = True
  ci.apply(cc.as_reader(), structs.CarControlSP(), 10_000_000)
  assert ctrl.steer_angles[3] == pytest.approx(1.001)
  save()
  params.get('PbmMvlSteeringStats', block=True)
  fresh = CarInterface(ci.CP, ci.CP_SP).CC.pbm_controller
  setup_pbm_learning(fresh, params)
  assert fresh.steer_angles == ctrl.steer_angles


def test_centering_guards_and_settings(params):
  ci = configured(Mode.MVL)
  params.put_bool('PbmMvlFork', False, block=True)
  center = MvlCentering.create(ci.CP, params)
  assert center.authority == 1. and center.offset == 0. and center.pause
  sm = road()
  assert center.update(sm, 0., True) > 0.
  for item, attr, value in ((sm['carState'], 'steeringPressed', True), (sm['carState'], 'canValid', False),
                            (sm['carState'], 'canTimeout', True), (sm['modelV2'].action, 'blendfulActive', True)):
    old = getattr(item, attr)
    setattr(item, attr, value)
    assert center.update(sm, .001, True) == .001
    setattr(item, attr, old)
    assert center.update(sm, 0., True) > 0.
  sm.valid['lateralManeuverPlan'] = True
  assert center.update(sm, -.001, True) == -.001
  sm.valid['lateralManeuverPlan'] = False
  sm.all_checks.return_value = False
  assert center.update(sm, .001, True) == .001
  params.put_bool("Blendful", True, block=True)
  # A saved preference alone cannot tell us whether the current model ran Blendful.
  standby = MvlCentering.create(ci.CP, params)
  fresh = road()
  assert standby.update(fresh, 0., True) > 0.
  fresh['modelV2'].action.blendfulActive = True
  assert standby.update(fresh, 0., True) == 0.
  fresh['modelV2'].action.blendfulActive = False
  assert standby.update(fresh, 0., True) > 0.
  params.put("PbmMvlOffsetCm", -20, block=True)
  params.put("PbmMvlModelAuthority", 60, block=True)
  params.put("PbmMvlPauseSignal", 0, block=True)
  new = MvlCentering.create(ci.CP, params)
  assert new.offset == -.2 and new.authority == .6 and not new.pause
  assert new.update(road(), 0., True) == 0.
  params.put("PbmMvlOffsetCm", 55, block=True)
  assert MvlCentering.create(ci.CP, params).offset == 0.
