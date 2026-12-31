"""CR-V settings, mode isolation and planner-to-controller integration with native MPC."""
import math
from unittest.mock import patch

import pytest

from opendbc.car import structs
from opendbc.car.honda import pbm_long
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.tests.test_angleptm import interface
from openpilot.common.params import Params
from openpilot.nrdr.features.longitudinal import mvl_planner, pbm_tuning, planner
from openpilot.nrdr.features.longitudinal.calibration import FACTOR_KEYS, setup_pbm_learning
from openpilot.nrdr.features.longitudinal.pbm_tuning import DriveTune, RESET_KEYS, TUNE_KEYS, load_tune
from openpilot.nrdr.tests.test_pbm_integration import simulated_messages
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.plannerd import make_longitudinal_planner


@pytest.fixture
def params(tmp_path, monkeypatch):
  params = Params(str(tmp_path))
  for module in (pbm_tuning, mvl_planner, planner):
    monkeypatch.setattr(module, "Params", lambda: params)
  return params


def configured(mode, acc_only=False, vin="1" * 17):
  ci = interface(long=True)
  ci.CP.carVin = vin
  pbm_long.configure(ci.CP, {"PbmLongMode": int(mode), "PbmAccOnly": acc_only})
  return CarInterface(ci.CP, ci.CP_SP)


def planned(mode, acc_only=False):
  ci = configured(mode, acc_only)
  return make_longitudinal_planner(ci.CP, convert_to_capnp(ci.CP_SP))


def messages():
  sm = simulated_messages()
  sm['controlsState'].longControlState = 'pid'
  sm['selfdriveState'].personality = 'standard'
  sm['modelV2'].action.desiredAcceleration = 0.
  sm['modelV2'].meta.disengagePredictions.brakePressProbs = [0., 0.]
  sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1., 1.]
  return sm


@pytest.mark.parametrize("mode", [Mode.MVL, Mode.BOSCH_A])
def test_learner_identity_reset_and_invalid_data(mode, params):
  def load(vin="1" * 17):
    ctrl = configured(mode, vin=vin).CC.pbm_controller
    save = setup_pbm_learning(ctrl, params)
    return ctrl, save

  def gas(ctrl):
    return ctrl.gasfactor if mode == Mode.MVL else ctrl.bosch_gas_factor

  key = FACTOR_KEYS[mode]
  ctrl, save = load()
  ctrl.set_factors(1.1, .85)
  save()
  record = params.get(key, block=True)
  assert gas(load()[0]) == 1.1
  assert gas(load("2" * 17)[0]) == 1.
  assert gas(load("")[0]) == 1.
  for bad in (record["factors"], dict(record, version=0), dict(record, digest="bad"),
              dict(record, factors=[1.2, *record["factors"][1:]]), dict(record, mode=1)):
    params.put(key, bad, block=True)
    assert gas(load()[0]) == 1.
  params.put(key, record, block=True)
  other = Mode.MVL if mode == Mode.BOSCH_A else Mode.BOSCH_A
  params.put_bool(RESET_KEYS[other], True, block=True)
  assert gas(load()[0]) == 1.1
  params.put_bool(RESET_KEYS[mode], True, block=True)
  assert gas(load()[0]) == 1.
  assert params.get(key) is None
  assert not params.get_bool(RESET_KEYS[mode]) and params.get_bool(RESET_KEYS[other])


@pytest.mark.parametrize("mode,boost", [(Mode.MVL, "PbmMvlBoost"), (Mode.BOSCH_A, "PbmBoschBoost")])
def test_assist_or_boost_never_stack(mode, boost, params):
  params.put_bool(boost, True, block=True)
  pl = planned(mode)
  pl.e2e_set_speed.params = params
  sm = messages()
  pl.update(sm)
  assert pl.sp_boost.total_boost > 0.
  sm['carState'].brakePressed = True
  pl.update(sm)
  assert pl.sp_boost.total_boost == 0.
  sm['carState'].brakePressed = False
  params.put_bool("ExperimentalModeSetSpeed", True, block=True)
  pl.e2e_set_speed.frame = -1
  for _ in range(40):
    pl.update(sm)
  assert pl.e2e_set_speed.lift > 0. and pl.sp_boost.total_boost == 0.
  sm['modelV2'].action.shouldStop = True
  sm['modelV2'].action.desiredAcceleration = -1.2
  pl.update(sm)
  assert pl.e2e_set_speed.lift == pl.sp_boost.total_boost == 0.
  assert pl.output_should_stop and pl.output_a_target <= -1.19
  sm = messages()
  acc = planned(mode, True)
  acc.e2e_set_speed.params = params
  acc.update(sm)
  assert acc.e2e_set_speed.lift == acc.sp_boost.total_boost == 0.


def test_mvl_native_boost_and_assist_fade(params):
  pl = planned(Mode.MVL)
  assert pl.sp_boost is None
  sm = messages()
  for _ in range(12):
    pl.update(sm)
  assert pl.accel_boost.boost_eligible
  sm['carState'].gasPressed = True
  pl.update(sm)
  assert pl.accel_boost.total_boost > 0.
  sm['carState'].gasPressed = False
  pl.e2e_set_speed.lift = .5
  pl.e2e_set_speed.e2e = .5
  pl.update(sm)
  assert pl.accel_boost.total_boost == 0.


@pytest.mark.parametrize("mode", [Mode.MVL, Mode.BOSCH_A])
def test_tune_reaches_solver_and_stop_controller(mode, params):
  before = planned(mode)
  raw = {"t_follow_offsets": {"standard": .3}, "low_speed_jerk_scale": 1.5,
         "jerk_factors": {"standard": {"a_change": .8, "j_ego": 1.4}},
         "a_cruise_max_scale": [.7, .6, .5, .8], "stop_distance": 7.,
         "stopping_decel_rate": 1.4, "v_ego_stopping": .7, "stopping": {"l2_enable": 0.}}
  params.put(TUNE_KEYS[mode], raw, block=True)
  pl = planned(mode)
  sm = messages()
  assert pl.mpc.drive_tune.settings() == load_tune(mode, params).settings()
  assert before.mpc.drive_tune.t_follow_offset("standard") == 0.
  with patch.object(pl.mpc, "set_cost_weights") as weights:
    pl.mpc.set_weights(True, personality=1)
    assert weights.call_args.args[0][-2:] == pytest.approx([240., 10.5])
  for obj in (before, pl):
    obj.update(sm)
    assert obj.mpc.solution_status == 0
  assert before.mpc.params[0, 4] == pytest.approx(1.45)
  assert pl.mpc.params[0, 4] == pytest.approx(1.75)
  assert (pl.cruise_values[1] if mode == Mode.MVL else pl.nrdr.max_accel(10.)) == pytest.approx(.96)
  ci = configured(mode)
  lc = LongControl(ci.CP, ci.CP_SP)
  assert lc.drive_tune.v_ego_stopping == .7
  assert lc.update(True, structs.CarState(vEgo=.1), 0., True, [-3.5, 2.], drel=2.) == pytest.approx(-.014)
  other = Mode.MVL if mode == Mode.BOSCH_A else Mode.BOSCH_A
  assert planned(other).mpc.drive_tune.t_follow_offset("standard") == 0.
  assert planned(Mode.STANDARD).mpc.drive_tune is None


def test_bosch_adaptive_hold(params):
  params.put(TUNE_KEYS[Mode.BOSCH_A], {"stopping": {"hold_accel": -.45, "proximity_scale_m": 4.}}, block=True)
  ci = configured(Mode.BOSCH_A)
  lc = LongControl(ci.CP, ci.CP_SP)
  cs = structs.CarState(vEgo=0.)
  assert lc.update(True, cs, 0., True, [-3.5, 2.], drel=2.) == pytest.approx(-.3 * .3 * .5 * .01)
  cs.vEgo = .25
  for _ in range(1200):
    accel = lc.update(True, cs, 0., True, [-3.5, 2.], drel=2.)
  assert accel == pytest.approx(-.45)
  cs.vEgo = 0.
  for _ in range(1600):
    accel = lc.update(True, cs, 0., True, [-3.5, 2.], drel=2.)
  assert accel == pytest.approx(-1.)  # NRDR retains firm hold after the rolling phase.


@pytest.mark.parametrize("mode", [Mode.BOSCH_A, Mode.MVL])
def test_tune_invalid_fallback_and_bounds(mode):
  data = {"v_ego_stopping": math.inf, "stopping_decel_rate": True, "comfort_brake": math.nan, "stop_distance": 4.5,
          "a_cruise_max_scale": [1., 1., 1., 10 ** 400], "t_follow_offsets": {"aggressive": -.35},
          "jerk_factors": {"relaxed": {"a_change": None, "j_ego": 1e5}}}
  tune = DriveTune(mode, data)
  assert tune.v_ego_stopping == (.3 if mode == Mode.MVL else .5)
  assert tune.stopping_decel_rate == (1. if mode == Mode.MVL else .3)
  assert tune.stop_distance == 6. and tune.comfort_brake == 2.5
  assert tune.t_follow_offset("aggressive") == 0.
  assert tune.jerk_factors("relaxed", (1., 1.)) == (1., 3.)
  assert tune.a_cruise_max_scale == (1.,) * 4


def test_import_is_explicit_bounded_and_mode_scoped(tmp_path, params):
  path = tmp_path / "nrdr_long_tune.json"
  for invalid in (b'{"bogus":1}', b'[]', b'{"stopping":"bad"}', b'{"comfort_brake":NaN}', b'{' * 65537):
    path.write_bytes(invalid)
    with pytest.raises(ValueError):
      pbm_tuning.import_tune(Mode.BOSCH_A, path)
  path.write_text('{"t_follow_offsets":{"standard":0.5},"stopping":{"pitch_margin":1.25}}')
  data = pbm_tuning.import_tune(Mode.BOSCH_A, path)
  assert data["stopping"]["pitch_margin"] == 1.25
  assert "stopping" not in pbm_tuning.import_tune(Mode.MVL, path)
  assert params.get(TUNE_KEYS[Mode.BOSCH_A]) is None
  params.put(TUNE_KEYS[Mode.BOSCH_A], data, block=True)
  assert load_tune(Mode.BOSCH_A, params).t_follow_offset("standard") == .5
  assert load_tune(Mode.MVL, params).t_follow_offset("standard") == 0.


@pytest.mark.parametrize("mode", [Mode.MVL, Mode.BOSCH_A])
def test_tuned_commands_obey_honda_safety(mode, params):
  from opendbc.car.honda.tests.test_angleptm import packet
  from opendbc.safety.tests.libsafety import libsafety_py

  params.put(TUNE_KEYS[mode], {"stopping_decel_rate": 2., "stop_accel": -3.5, "a_cruise_max_scale": [1.5]*4}, block=True)
  ci = configured(mode)
  ci.update([])
  cfg = ci.CP.safetyConfigs[-1]
  safety = libsafety_py.libsafety
  safety.init_tests()
  assert cfg.safetyParam == 0x3003
  assert safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam) == 0
  lc = LongControl(ci.CP, ci.CP_SP)
  pl = make_longitudinal_planner(ci.CP, convert_to_capnp(ci.CP_SP))
  sm = messages()
  cs = ci.CS.out
  cs.vEgo = 12.
  cc = structs.CarControl(enabled=True, longActive=True)
  active_commands = 0
  for i in range(200):
    if i == 100:
      sm['modelV2'].action.shouldStop = True
      sm['modelV2'].action.desiredAcceleration = -2.
    if i % 5 == 0:
      pl.update(sm)
    cc.actuators.accel = float(lc.update(True, cs, pl.output_a_target, pl.output_should_stop, [-3.5, 2.]))
    cc.actuators.longControlState = lc.long_control_state
    _, packets = ci.apply(cc.as_reader(), structs.CarControlSP(), i * 10_000_000)
    if i % 2 == 0:
      msg, = [m for m in packets if m[0] == 0x1df]
      gas = int.from_bytes(msg[1][:2], "big", signed=True)
      accel = int.from_bytes(msg[1][3:5], "big", signed=True) >> 5
      if i >= 100:
        assert gas == -30000 and accel <= 0
      safety.set_controls_allowed(True)
      assert safety.safety_tx_hook(packet(*msg))
      safety.set_controls_allowed(False)
      # The hook allows the inactive gas sentinel with zero encoded acceleration.
      neutral = gas == -30000 and accel == 0
      active_commands += int(not neutral)
      assert bool(safety.safety_tx_hook(packet(*msg))) == neutral
  assert active_commands > 50
