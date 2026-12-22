"""Honda steer-threshold learner (opendbc/car/honda/steer_threshold_learner.py, ported from mvl-boston/opendbc c950f161)
behind the HondaSteerThresholdLearner toggle, off by default.

Off: steeringPressed is the stock STEER_THRESHOLD compare, exactly. On: chatter through the threshold raises the multiplier
(x1.10 per step, clamped to 5.0) and persists it in HondaSteerThresholdFactorParams.
"""
from types import SimpleNamespace

import pytest

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda import carstate
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.steer_threshold_learner import FACTOR_MAX, FACTOR_STEP, INCIDENT_COUNT, PARAM_KEY
from opendbc.car.honda.values import CAR, STEER_THRESHOLD
from openpilot.starpilot.car.honda import steer_threshold
from openpilot.starpilot.controller_extensions import configure_controller

IDENTITY = CAR.HONDA_CIVIC


class FakeParams:
  def __init__(self, **values):
    self.values = values
    self.puts = {}

  def get_param_path(self, key):
    return "/nonexistent/" + key

  def get(self, key, block=False, return_default=False):
    return self.values.get(key)

  def put(self, key, value, block=False):
    self.puts[key] = value
    self.values[key] = value


def _ci(on):
  cp = CarInterface.get_params(IDENTITY, gen_empty_fingerprint(), [], False, False, False)
  ci = CarInterface(cp)
  ci.update([])
  params = FakeParams(HondaSteerThresholdLearner=on)
  configure_controller(ci, params)
  ci.can_parsers[Bus.pt].vl["STEER_STATUS"]["STEER_CONTROL_ACTIVE"] = 1   # the EPS says it is reacting (this DBC has the bit)
  return ci, params


def _pressed(ci, torque):
  ci.can_parsers[Bus.pt].vl["STEER_STATUS"]["STEER_TORQUE_SENSOR"] = torque
  return ci.CS.update(ci.can_parsers).steeringPressed


@pytest.fixture
def clock(monkeypatch):
  now = {"t": 0.0}
  monkeypatch.setattr(carstate, "time", SimpleNamespace(monotonic=lambda: now["t"]))
  return now


def _chatter(ci, clock, rounds, high=100000.0):
  for _ in range(rounds):
    for torque in (high, 0.0):
      _pressed(ci, torque)
      clock["t"] += 0.1


def test_toggle_defaults_off_and_unregistered_key_reads_off():
  assert steer_threshold.enabled(FakeParams()) is False
  class Broken:
    def get(self, *args, **kwargs):
      raise RuntimeError("UnknownKeyName")
  assert steer_threshold.enabled(Broken()) is False


def test_toggle_off_leaves_the_threshold_unchanged(clock):
  ci, params = _ci(on=False)
  assert ci.CS.steer_threshold_learner is None
  thr = STEER_THRESHOLD.get(IDENTITY, 1200)
  _chatter(ci, clock, 2 * INCIDENT_COUNT)   # the chatter that would raise the factor with the toggle on
  for torque, expected in ((thr - 1, False), (thr, False), (thr + 1, True), (-thr - 1, True), (-thr, False)):
    assert _pressed(ci, torque) is expected
  assert not params.puts


def test_toggle_on_chatter_raises_the_factor_and_persists_it(clock):
  ci, params = _ci(on=True)
  learner = ci.CS.steer_threshold_learner
  assert learner is not None and learner.factor == 1.0
  thr = STEER_THRESHOLD.get(IDENTITY, 1200)
  assert _pressed(ci, thr + 1) is True          # factor 1.0: the stock compare
  _chatter(ci, clock, INCIDENT_COUNT)
  assert learner.factor == pytest.approx(FACTOR_STEP)
  assert params.puts[PARAM_KEY] == pytest.approx(FACTOR_STEP)
  assert _pressed(ci, thr + 1) is False         # the same torque no longer presses
  assert _pressed(ci, thr * FACTOR_STEP + 1) is True


def test_factor_is_clamped_to_five(clock):
  ci, params = _ci(on=True)
  _chatter(ci, clock, 40 * INCIDENT_COUNT, high=10_000_000.0)   # 1.1 ** 17 > 5
  assert ci.CS.steer_threshold_learner.factor == FACTOR_MAX == 5.0
  assert params.puts[PARAM_KEY] == FACTOR_MAX


def test_saved_factor_is_loaded_at_start():
  cp = CarInterface.get_params(IDENTITY, gen_empty_fingerprint(), [], False, False, False)
  ci = CarInterface(cp)
  configure_controller(ci, FakeParams(HondaSteerThresholdLearner=True, **{PARAM_KEY: 2.0}))
  assert ci.CS.steer_threshold_learner.factor == 2.0


def test_carstate_takes_the_eps_bit_where_the_dbc_has_it():
  ci, _ = _ci(on=True)
  assert ci.CS.update(ci.can_parsers) and ci.CS.steer_control_from_eps and ci.CS.steer_control_active is True
  ci.can_parsers[Bus.pt].vl["STEER_STATUS"]["STEER_CONTROL_ACTIVE"] = 0
  ci.CS.update(ci.can_parsers)
  assert ci.CS.steer_control_active is False
  ci.CS.out = structs.CarState(vEgo=20.0)
  ci.apply(structs.CarControl(enabled=True, latActive=True).as_reader(), 10_000_000)
  assert ci.CS.steer_control_active is False   # the controller's request does not overwrite the EPS's word


def test_controller_tells_carstate_when_it_steers():
  # a DBC without the EPS bit (the d_ext ones): the controller's request stands in
  ci, _ = _ci(on=True)
  ci.CS.steer_control_from_eps = False
  ci.CS.steer_control_active = False
  ci.CS.out = structs.CarState(vEgo=20.0)
  ci.apply(structs.CarControl(enabled=True, latActive=True).as_reader(), 10_000_000)
  assert ci.CS.steer_control_active is True
  ci.apply(structs.CarControl(enabled=False, latActive=False).as_reader(), 20_000_000)
  assert ci.CS.steer_control_active is False
