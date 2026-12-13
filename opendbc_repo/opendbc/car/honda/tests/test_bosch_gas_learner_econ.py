"""ECON-aware split of the Civic gas learner. Evidence: unit tests only (static)."""
import math
import random
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.honda import bosch_gas_learner as gl
from opendbc.car.honda.tests import bosch_gas_learner_frozen_pre_econ as old
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CarControllerParams

FLAT = gl.CIVIC_PITCH_BIAS


def _args(rng):
  return dict(accel_cmd=rng.uniform(-1.0, 2.0), a_ego=rng.uniform(-1.0, 2.0), gas_pedal_force=rng.uniform(-0.5, 2.2),
              wind_brake_ms2=rng.uniform(0.0, 0.5), engaged=rng.random() > 0.1, gas_pressed=rng.random() > 0.95,
              brake_pressed=rng.random() > 0.95, v_ego=rng.uniform(0.0, 30.0), pitch=FLAT + rng.uniform(-0.03, 0.03),
              at_accel_max=rng.random() > 0.9)


def _steady(learner, n, force=1.0, cmd=1.0, a_ego=0.8):
  for _ in range(n):
    learner.update(cmd, a_ego, force, 0.1, True, False, False, 20.0, FLAT, False)


def test_econ_constant_is_bit_identical_to_the_old_learner():
  rng = random.Random(7)
  new, ref = gl.CivicGasLearner(1.1, 0.9), old.CivicGasLearner(1.1, 0.9)
  for i in range(20000):
    a = _args(rng)
    if i % 1500 < 700:  # long steady stretches so the learner actually moves
      a.update(accel_cmd=1.0, a_ego=0.7, gas_pedal_force=1.2, engaged=True, gas_pressed=False, brake_pressed=False,
               v_ego=20.0, pitch=FLAT, at_accel_max=False)
    new.set_econ(False)  # what the controller does every tick with ECON off
    assert new.update(**a) == ref.update(**a)
    assert (new.raw_gasfactor, new.raw_windfactor, new.learning, new.last_gas_error) == \
           (ref.raw_gasfactor, ref.raw_windfactor, ref.learning, ref.last_gas_error)
  assert new.raw_gasfactor != 1.1  # the sequence did learn


def test_slot_swap_keeps_both_values_over_several_toggles():
  lr = gl.CivicGasLearner(1.0, 1.0)
  _steady(lr, 600)
  off_val = lr.raw_gasfactor
  assert off_val > 1.0
  lr.set_econ(True)
  assert lr.raw_gasfactor == off_val  # fresh ECON-on slot starts from the ECON-off value, not 1.0
  lr._econ_slot_on = 1.3  # pretend the on slot learned something else
  lr.raw_gasfactor = 1.3
  for _ in range(4):
    lr.set_econ(False)
    assert lr.raw_gasfactor == off_val and lr.off_gasfactor == off_val
    lr.set_econ(True)
    assert lr.raw_gasfactor == 1.3 and lr.off_gasfactor == off_val  # saved value is the off slot while ECON is on


def test_fresh_econ_on_slot_seeds_from_current_off_value_and_not_one():
  lr = gl.CivicGasLearner(1.18, 1.0)
  lr.set_econ(True)
  assert lr.raw_gasfactor == 1.18
  lr2 = gl.CivicGasLearner(0.85, 1.0)
  lr2.set_econ(True)
  assert lr2.raw_gasfactor == 0.85


def test_learning_is_frozen_for_two_seconds_after_a_switch_and_resumes():
  lr = gl.CivicGasLearner(1.0, 1.0)
  _steady(lr, 100)
  lr.set_econ(True)
  start = lr.raw_gasfactor
  assert gl.ECON_FREEZE_TICKS == 100
  for _ in range(gl.ECON_FREEZE_TICKS):
    lr.update(1.0, 0.8, 1.0, 0.1, True, False, False, 20.0, FLAT, False)
    assert not lr.learning and lr.raw_gasfactor == start
  _steady(lr, 40)  # the deque is refilled (26 ticks) -> learning resumes
  assert lr.learning and lr.raw_gasfactor > start


def test_switch_clears_the_lag_deque():
  lr = gl.CivicGasLearner(1.0, 1.0)
  _steady(lr, 60)
  assert len(lr._accel_deque) == gl.LAG_TICKS + 1
  lr.set_econ(True)
  assert len(lr._accel_deque) == 0
  # old-mode samples never come back: after the freeze the lagged command is one sent after the switch
  for _ in range(gl.ECON_FREEZE_TICKS):
    lr.update(0.2, 0.2, 1.0, 0.1, True, False, False, 20.0, FLAT, False)
  assert set(lr._accel_deque) == {0.2}


def test_applied_factor_ramps_to_the_new_slot_in_about_one_second():
  lr = gl.CivicGasLearner(1.0, 1.0)
  lr.set_econ(True)
  lr._econ_slot_on = lr.raw_gasfactor = 1.4
  lr.set_econ(False)
  lr.set_econ(True)  # on-slot 1.4, applied factor still ~1.0
  lr.gasfactor = 1.0
  seen = []
  for _ in range(gl.ECON_RAMP_TICKS):
    lr.update(1.0, 1.0, 1.0, 0.1, False, False, False, 20.0, FLAT, False)
    seen.append(lr.gasfactor)
  assert all(b >= a for a, b in zip(seen, seen[1:]))
  assert abs(seen[-1] - lr.raw_gasfactor) < 1e-9 and max(b - a for a, b in zip(seen, seen[1:])) < 0.02  # no step


def test_unchanged_econ_state_is_a_no_op():
  lr = gl.CivicGasLearner(1.1, 1.0)
  lr.set_econ(False)
  assert lr._freeze_ticks == 0 and lr._ramp_ticks == 0
  lr.set_econ(True)
  frozen = lr._freeze_ticks
  lr.set_econ(True)
  assert lr._freeze_ticks == frozen


def test_load_resets_to_the_saved_off_slot():
  lr = gl.CivicGasLearner(1.0, 1.0)
  lr.set_econ(True)
  lr.load(1.2, 0.9)
  assert not lr.econ_on and lr.raw_gasfactor == 1.2 and lr.off_gasfactor == 1.2 and lr._econ_slot_on is None


def _owner():
  cp = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)
  return BoschLongitudinal(cp, CarControllerParams(cp))


def _tick(ctrl, **cs_extra):
  cc = structs.CarControl(longActive=True)
  cc.actuators.longControlState = "pid"
  cs = SimpleNamespace(out=SimpleNamespace(vEgo=20.0, aEgo=0.7, gasPressed=False, brakePressed=False), **cs_extra)
  ctrl.pitch = FLAT
  ctrl.update(cc, cs, 1.0)


def test_controller_missing_econ_attribute_is_econ_off_and_saves_the_off_slot():
  ctrl = _owner()
  for _ in range(50):
    _tick(ctrl)  # CS without econ_on: same as ECON off
  assert not ctrl.civic_learner.econ_on
  for _ in range(50):
    _tick(ctrl, econ_on=True)
  assert ctrl.civic_learner.econ_on
  off = ctrl.civic_learner.off_gasfactor
  for _ in range(400):
    _tick(ctrl, econ_on=True)
  assert ctrl.bosch_gas_factor == off  # the persisted value (HondaGasFactorParams) is still the ECON-off slot
  assert ctrl.civic_learner.raw_gasfactor != off
  _tick(ctrl)  # message gone -> ECON off again
  assert not ctrl.civic_learner.econ_on


def test_persistence_round_trip_saves_the_off_slot_only(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  from opendbc.car.honda.tests.test_bosch_gas_learner import FakeParams
  ctrl = _owner()
  params = FakeParams(1.0, 1.0)
  persist = BoschLearningParams(params, ctrl, meta_path=str(tmp_path / "meta.json"))
  for _ in range(100):
    _tick(ctrl)
  ctrl.civic_learner.set_econ(True)
  ctrl.civic_learner.raw_gasfactor = 1.45
  _tick(ctrl, econ_on=True)
  persist.persist(6000)
  assert math.isclose(float(params.get("HondaGasFactorParams")), ctrl.civic_learner.off_gasfactor)
  assert float(params.get("HondaGasFactorParams")) != 1.45


def _civic_cs_and_parsers(extra=None):
  from opendbc.car.honda.carstate import CarState
  cp = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], False, False, False)
  cs = CarState(cp)
  return cp, cs, cs.get_can_parsers(cp)


def test_carstate_econ_missing_is_off_then_follows_the_message_then_goes_stale():
  from opendbc.can.packer import CANPacker
  from opendbc.car.honda.values import DBC
  from opendbc.car import Bus
  cp, cs, parsers = _civic_cs_and_parsers()
  from opendbc.car.honda.hondacan import CanBus
  bus = CanBus(cp).pt
  pt = parsers[Bus.pt]
  cs.update(parsers)
  assert cs.econ_on is False  # message never seen
  packer = CANPacker(DBC[CAR.HONDA_CIVIC_BOSCH][Bus.pt])
  t = 10_000_000_000
  for val, want in ((1, True), (0, False), (1, True)):
    m = packer.make_can_msg("ECON_STATUS", 0, {"ECON_ON": val})
    pt.update([[t, [(m[0], m[1], bus)]]])
    cs.update(parsers)
    assert cs.econ_on is want
    t += 100_000_000
  # other traffic keeps arriving but ECON_STATUS has not been seen for > ECON_STALE_NS -> unknown -> off
  other = packer.make_can_msg("POWERTRAIN_DATA", 0, {})
  pt.update([[t + 3_000_000_000, [(other[0], other[1], bus)]]])
  cs.update(parsers)
  assert cs.econ_on is False


def test_other_cars_do_not_parse_econ_status():
  from opendbc.car.honda.carstate import CarState
  cp = CarInterface.get_params(CAR.HONDA_CRV_5G, gen_empty_fingerprint(), [], False, False, False)
  cs = CarState(cp)
  parsers = cs.get_can_parsers(cp)
  from opendbc.car import Bus
  assert 545 not in parsers[Bus.pt].addresses
  cs.update(parsers)
  assert cs.econ_on is False


# ---- ECON-on slot persistence (HondaGasFactorEconParams; 0.0 = unset) ----
class _EconParams:
  def __init__(self, gas=1.0, wind=1.0, econ=0.0):
    self.values = {"HondaGasFactorParams": gas, "HondaWindFactorParams": wind, "HondaGasFactorEconParams": econ}

  def get(self, key, return_default=False):
    return self.values[key]

  def put(self, key, value, block=False):
    self.values[key] = value


def test_load_econ_slot_valid_value_is_kept_and_used_on_first_switch():
  lr = gl.CivicGasLearner(1.0, 1.0)
  lr.load(1.1, 0.9, 1.35)
  assert lr._econ_slot_on == 1.35 and lr.econ_gasfactor == 1.35 and lr.off_gasfactor == 1.1
  lr.set_econ(True)
  assert lr.raw_gasfactor == 1.35 and lr.econ_gasfactor == 1.35 and lr.off_gasfactor == 1.1


def test_load_econ_unset_matches_old_behaviour():
  for econ in (None, 0.0):
    lr = gl.CivicGasLearner(1.0, 1.0)
    lr.load(1.2, 0.9, econ)
    assert lr._econ_slot_on is None and lr.econ_gasfactor is None
    lr.set_econ(True)
    assert lr.raw_gasfactor == 1.2  # seeded from the off slot
  a, b = gl.CivicGasLearner(1.0, 1.0), gl.CivicGasLearner(1.0, 1.0)
  a.load(1.2, 0.9)
  b.load(1.2, 0.9, None)
  assert vars(a).keys() == vars(b).keys() and all(vars(a)[k] == vars(b)[k] for k in vars(a) if k != "_accel_deque")


def test_load_econ_out_of_range_or_nan_is_unset():
  for bad in (float("nan"), float("inf"), -float("inf"), 0.29, 1.61, -1.0, 3.0):
    lr = gl.CivicGasLearner(1.0, 1.0)
    lr.load(1.2, 0.9, bad)
    assert lr._econ_slot_on is None and lr.econ_gasfactor is None, bad
  lr = gl.CivicGasLearner(1.0, 1.0)
  lr.load(1.2, 0.9, 0.4)  # valid for storage but under the Civic floor: clamped like any load
  assert lr._econ_slot_on == gl.CIVIC_CALIB.gas_hard_lo


def test_econ_gasfactor_tracks_the_active_slot():
  lr = gl.CivicGasLearner(1.0, 1.0)
  lr.load(1.1, 1.0, 1.3)
  lr.set_econ(True)
  lr.raw_gasfactor = 1.4
  assert lr.econ_gasfactor == 1.4 and lr.off_gasfactor == 1.1
  lr.set_econ(False)
  assert lr.econ_gasfactor == 1.4 and lr.off_gasfactor == lr.raw_gasfactor == 1.1


def test_controller_set_factors_exposes_econ():
  ctrl = _owner()
  assert ctrl.bosch_gas_factor_econ is None
  ctrl.set_factors(1.1, 0.9, 1.3)
  assert ctrl.bosch_gas_factor == 1.1 and ctrl.bosch_gas_factor_econ == 1.3
  ctrl.set_factors(1.1, 0.9)
  assert ctrl.bosch_gas_factor_econ is None


def test_persistence_round_trip_econ_slot(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  meta = str(tmp_path / "meta.json")
  ctrl = _owner()
  params = _EconParams()
  persist = BoschLearningParams(params, ctrl, meta_path=meta)  # first run writes the meta; econ unset
  assert ctrl.bosch_gas_factor_econ is None
  persist.persist(6500)
  assert params.values["HondaGasFactorEconParams"] == 0.0  # unlearned slot is never written
  for _ in range(100):
    _tick(ctrl)
  ctrl.civic_learner.set_econ(True)
  ctrl.civic_learner.raw_gasfactor = 1.45
  _tick(ctrl, econ_on=True)
  persist.persist(6000 + 400)
  assert params.values["HondaGasFactorEconParams"] == 0.0  # only slot 500 writes it
  persist.persist(12500)
  saved = params.values["HondaGasFactorEconParams"]
  assert saved == ctrl.civic_learner.econ_gasfactor and 0.3 <= saved <= 1.6
  puts = []
  orig = params.put
  params.put = lambda k, v, block=False: (puts.append(k), orig(k, v))
  persist.persist(18500)
  assert "HondaGasFactorEconParams" not in puts  # unchanged: no rewrite
  # restart: a fresh controller loads both slots
  ctrl2 = _owner()
  BoschLearningParams(params, ctrl2, meta_path=meta)
  assert ctrl2.bosch_gas_factor_econ == saved
  assert ctrl2.civic_learner._econ_slot_on == saved and ctrl2.bosch_gas_factor == params.values["HondaGasFactorParams"]


def test_persistence_bad_stored_econ_is_unset(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  meta = str(tmp_path / "meta.json")
  BoschLearningParams(_EconParams(), _owner(), meta_path=meta)  # record the meta so the reset path is not taken
  for bad in (float("nan"), 7.0, 0.1, "garbage", 0.0):
    ctrl = _owner()
    BoschLearningParams(_EconParams(1.2, 0.9, bad), ctrl, meta_path=meta)
    assert ctrl.bosch_gas_factor_econ is None and ctrl.bosch_gas_factor == 1.2, bad


def test_persistence_missing_econ_key_is_unset_and_does_not_raise(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  from opendbc.car.honda.tests.test_bosch_gas_learner import FakeParams  # no econ key at all (stale artifact)
  meta = str(tmp_path / "meta.json")
  fake = FakeParams(1.2, 0.9)
  BoschLearningParams(fake, _owner(), meta_path=meta)
  ctrl = _owner()
  persist = BoschLearningParams(fake, ctrl, meta_path=meta)
  assert ctrl.bosch_gas_factor_econ is None
  persist.owner.bosch_gas_factor_econ = 1.3
  persist.persist(6500)  # KeyError-free even if the put is refused
  assert "HondaGasFactorEconParams" in fake.values  # FakeParams accepts the put; a real unregistered key is swallowed


def test_version_reset_clears_the_econ_slot(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  meta = str(tmp_path / "meta.json")
  params = _EconParams(1.4, 0.7, 1.3)
  ctrl = _owner()
  BoschLearningParams(params, ctrl, meta_path=meta)  # no meta file: old math, reset
  assert params.values == {"HondaGasFactorParams": ctrl.learner_start_gas, "HondaWindFactorParams": 1.0, "HondaGasFactorEconParams": 0.0}
  assert ctrl.bosch_gas_factor_econ is None
  params.values["HondaGasFactorEconParams"] = 1.3  # learned on the new math
  ctrl2 = _owner()
  BoschLearningParams(params, ctrl2, meta_path=meta)
  assert ctrl2.bosch_gas_factor_econ == 1.3


def test_other_cars_do_not_get_an_econ_slot(tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  cp = CarInterface.get_params(CAR.HONDA_ACCORD, gen_empty_fingerprint(), [], True, False, False)
  ctrl = BoschLongitudinal(cp, CarControllerParams(cp))
  BoschLearningParams(_EconParams(1.4, 0.7, 1.3), ctrl, meta_path=str(tmp_path / "meta.json"))
  assert ctrl.bosch_gas_factor_econ is None
