"""Offline CR-V tests with staging messages, CAN packer, radar fusion and native MPC."""
import math
import time
from unittest.mock import Mock

import numpy as np
import pytest

from opendbc.car import structs
from opendbc.car.honda import pbm_long
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests.test_angleptm import interface
from opendbc.car.honda.values import CAR, HondaFlags
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.nrdr.features.longitudinal.bosch_a.model_lead_qualification import qualified_model_leads
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.plannerd import make_longitudinal_planner
from openpilot.selfdrive.controls.radard import RadarD
from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params, setup_pbm_learning


@pytest.mark.parametrize("mode", list(pbm_long.Mode))
@pytest.mark.parametrize("radar", [False, True])
def test_factory_acc_never_takes_longitudinal_ownership(mode, radar):
  ci = interface(long=False)
  cp = ci.CP
  safety = cp.safetyConfigs[-1].safetyParam
  pbm_long.configure(cp, {"PbmLongMode": int(mode), "PbmRadar": radar, "PbmEcon": True})
  assert not cp.openpilotLongitudinalControl and not pbm_long.enabled(cp)
  assert cp.radarUnavailable != radar
  assert cp.safetyConfigs[-1].safetyParam == safety
  assert cp.flags & HondaFlags.MEPS_ANGLE_MODE
  assert CarInterface(cp, ci.CP_SP).CC.pbm_controller is None
  assert (CarInterface.RadarInterface(cp, ci.CP_SP).bosch_a is not None) == radar
  assert type(make_longitudinal_planner(cp, convert_to_capnp(ci.CP_SP))) is LongitudinalPlanner


def test_defaults_and_unsupported_cars(tmp_path):
  settings = {key: value for row in initialize_params(Params(str(tmp_path))) for key, value in row.items()}
  assert settings["PbmLongMode"] == 0 and not settings["PbmRadar"] and not settings["PbmAccOnly"]
  for choice in (0, 4, -1, "3", True):
    cp = interface(long=True).CP
    pbm_long.configure(cp, {"PbmLongMode": choice})
    assert not pbm_long.enabled(cp) and cp.radarUnavailable
  cp = interface(car=CAR.HONDA_CIVIC_BOSCH, long=True).CP
  before = cp.to_dict()
  pbm_long.configure(cp, {"PbmLongMode": 3, "PbmRadar": True})
  assert cp.to_dict() == before


@pytest.mark.parametrize("mode", [1, 2, 3])
def test_commands_and_disengagement(mode, tmp_path):
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": mode})
  ci = CarInterface(ci.CP, ci.CP_SP)
  ci.update([])
  ctrl = ci.CC.pbm_controller
  assert (ctrl is None) == (mode == 1)
  assert ci.CP.flags & HondaFlags.MEPS_ANGLE_MODE
  if ctrl is not None:
    params = Params(str(tmp_path))
    save = setup_pbm_learning(ctrl, params)
  for i in range(120):
    active = i < 100
    cc = structs.CarControl(longActive=active, enabled=active)
    cc.orientationNED = [0., 0.02, 0.]
    cc.actuators.accel = 1.0 if i < 30 else -1.0
    cc.actuators.longControlState = 'pid' if i < 80 else 'stopping'
    output, messages = ci.apply(cc.as_reader(), structs.CarControlSP(), i * 10_000_000)
    assert any(m[0] == 0xe4 for m in messages)
    if i % 2 == 0:
      acc, = [m[1] for m in messages if m[0] == 0x1df]
      gas = int.from_bytes(acc[:2], "big", signed=True)
      assert -3.5 <= output.accel <= 2.
      if i == 0:
        assert 0 < gas <= 1600
      if i >= 60:
        assert gas == -30000
      if not active:
        assert output.accel == 0.
  if ctrl is not None:
    save()
    saved = params.get("PbmMvlFactors" if mode == 2 else "PbmBoschFactors", block=True)
    assert len(saved) == (3 if mode == 2 else 2) and all(map(math.isfinite, saved))
    restored = CarInterface(ci.CP, ci.CP_SP).CC.pbm_controller
    setup_pbm_learning(restored, params)
    assert (restored.gasfactor if mode == 2 else restored.bosch_gas_factor) == saved[0]


def simulated_messages():
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters',
                            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', 'gpsLocation', 'gpsLocationExternal', 'radarTracks'])
  for service in sm.data:
    sm.data[service] = getattr(messaging.new_message(service), service)
    sm.seen[service] = sm.valid[service] = sm.alive[service] = True
  sm.all_checks = Mock(return_value=True)
  sm['carState'].vEgo = 12.
  sm['carState'].vCruise = sm['carState'].vCruiseCluster = 72.
  sm['selfdriveState'].enabled = sm['carControl'].enabled = sm['carControl'].longActive = True
  sm['vehicleParameters'].valid = True
  md = sm['modelV2']
  for key in ('position', 'velocity', 'acceleration', 'orientation', 'orientationRate'):
    for axis in 'xyz':
      setattr(getattr(md, key), axis, [12. if key == 'velocity' and axis == 'x' else 0.] * 33)
  md.orientationRate.z = [0.001] * 33
  md.position.t = [i / 4 for i in range(33)]
  md.action.desiredAcceleration = 0.5
  for lead in md.init('leadsV3', 3):
    lead.x = [21.52 + t * 6 for t in ModelConstants.LEAD_T_IDXS]
    lead.y = lead.a = [0.] * 6
    lead.v = [6.] * 6
    lead.t = list(ModelConstants.LEAD_T_IDXS)
    lead.xStd = lead.yStd = lead.aStd = lead.vStd = [1.] * 6
  md.leadsV3[0].prob = 0.99
  return sm


@pytest.mark.parametrize("mode,radar", [(1, True), (2, False), (2, True), (3, False)])
@pytest.mark.parametrize("acc_only,econ", [(True, False), (False, True)])
def test_fused_lead_to_solver(mode, radar, acc_only, econ):
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": mode, "PbmRadar": radar, "PbmEcon": econ, "PbmCurve": True, "PbmAccOnly": acc_only})
  cp, sp = ci.CP.as_reader(), convert_to_capnp(ci.CP_SP)
  planner = make_longitudinal_planner(cp, sp)
  rd = RadarD(cp, sp, cp.radarDelay)
  assert (rd.bosch_a_policy is not None) == (mode == 3 or (mode == 2 and radar))
  sm = simulated_messages()
  if not cp.radarUnavailable:
    point = sm['radarTracks'].init('points', 1)[0]
    point.trackId, point.dRel, point.yRel, point.vRel = 55, 20., 0., -6.
    point.deprecated.measured = True
  for i in range(30):
    sm.recv_frame['carState'] = sm.recv_frame['radarTracks'] = i
    sm['controlsState'].longControlState = 'pid' if i else 'off'
    now = time.monotonic_ns()
    sm['carState'].canValid = True
    sm['modelV2'].timestampEof = time.clock_gettime_ns(time.CLOCK_BOOTTIME) - 5_000_000
    for service in ('carState', 'modelV2', 'radarState'):
      sm.logMonoTime[service] = now - 2_000_000
      sm.recv_time[service] = now / 1e9
      sm.freq_ok[service] = True
    rd.update(sm, sm['radarTracks'])
    sm.data['radarState'] = rd.radar_state
    if mode != 2:
      assert qualified_model_leads(sm, time.monotonic_ns()) is not None
    planner.update(sm)
    assert np.isfinite(planner.v_desired_trajectory).all()
    assert planner.mpc.solution_status == 0
  assert rd.radar_state.leadOne.present
  assert rd.radar_state.leadOne.radar == (not cp.radarUnavailable)
  assert planner.output_a_target < 0.
  if econ:
    assert planner.mpc.params[0, 4] == pytest.approx(2.25)
  pm = Mock()
  planner.publish(sm, pm)
  assert {c.args[0] for c in pm.send.call_args_list} == {'longitudinalPlan', 'longitudinalPlanSP'}
  sm['radarTracks'].init('points', 0)
  rd.update(sm, sm['radarTracks'])
  assert not rd.tracks and not rd.radar_state.leadOne.radar


def test_pbm_stopping_resets_on_disengage():
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": 3})
  lc = LongControl(ci.CP, ci.CP_SP)
  cs = structs.CarState(vEgo=0.2)
  assert lc.update(True, cs, 0., True, [-3.5, 2.], pitch=0.05, drel=5.) < 0.
  assert lc.drel_filtered == 5.
  assert lc.update(False, cs, 0., False, [-3.5, 2.]) == 0.
  assert math.isinf(lc.drel_filtered)

@pytest.mark.parametrize("mode", [1, 2, 3])
def test_model_stop_and_driver_override(mode):
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": mode})
  planner = make_longitudinal_planner(ci.CP, convert_to_capnp(ci.CP_SP))
  sm = simulated_messages()
  sm['controlsState'].longControlState = 'pid'
  sm['modelV2'].action.desiredAcceleration = -1.5
  sm['modelV2'].action.shouldStop = True
  if mode != 2:
    planner.e2e_set_speed.params = Mock(get_bool=Mock(return_value=True))
  planner.update(sm)
  assert planner.output_should_stop and planner.output_a_target <= -1.5
  if mode != 2:
    assert planner.e2e_set_speed.lift == 0.
  sm['carState'].brakePressed = True
  sm['carControl'].longActive = False
  sm['controlsState'].longControlState = 'off'
  planner.update(sm)
  lc = LongControl(ci.CP, ci.CP_SP)
  assert lc.update(False, sm['carState'], planner.output_a_target, planner.output_should_stop, [-3.5, 2.]) == 0.


@pytest.mark.parametrize("mode", [1, 2, 3])
def test_no_gas_in_stop_state_on_grade(mode):
  ci = interface(long=True)
  pbm_long.configure(ci.CP, {"PbmLongMode": mode})
  ci = CarInterface(ci.CP, ci.CP_SP)
  ci.update([])
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.actuators.longControlState = 'stopping'
  cc.actuators.accel = -0.1
  cc.orientationNED = [0., 0.05, 0.]
  _, messages = ci.apply(cc.as_reader(), structs.CarControlSP(), 0)
  acc, = [m[1] for m in messages if m[0] == 0x1df]
  assert int.from_bytes(acc[:2], "big", signed=True) == -30000
