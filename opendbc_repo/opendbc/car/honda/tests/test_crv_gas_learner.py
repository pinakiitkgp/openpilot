import json

import pytest

from opendbc.car.honda.bosch_gas_alpha import PATH_ENV
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.crv_gas_learner import CrvGasLearner, LAG_TICKS, MAX_GAS_STEP, Sample, TICK_NS
from opendbc.car.honda.tests.test_bosch_gas_learner import FakeParams
from opendbc.car.honda.tests.test_bosch_longitudinal import inputs, owner
from opendbc.car.honda.values import CAR


@pytest.fixture
def controller(tmp_path, monkeypatch):
  monkeypatch.setenv(PATH_ENV, str(tmp_path / "legacy_alpha.json"))
  return owner(CAR.HONDA_CRV_5G)


def test_only_radar_harness_crv(controller):
  assert controller.crv_learner is not None
  assert owner(CAR.HONDA_ACCORD).crv_learner is None
  assert owner(CAR.HONDA_CIVIC_BOSCH).crv_learner is None
  controller.CP.radarUnavailable = True
  assert BoschLongitudinal(controller.CP, controller.params).crv_learner is None


def step(learner, tick, accel=0.5, measured=0.5, *, pitch=0., gas=1., alpha=0., speed=10., eligible=True):
  sample = Sample(tick * TICK_NS, accel, accel, pitch, speed)
  return learner.update(sample, measured, eligible=eligible, gas=gas, alpha=alpha, min_force=-0.2)


def test_matches_past_request_and_never_fills_history_with_first_command():
  learner = CrvGasLearner(1., 0.)
  for i in range(LAG_TICKS):
    assert step(learner, i, measured=0.) == (1., 0.)
  # Current command is higher, but the vehicle has delivered exactly what was requested 460 ms ago.
  assert step(learner, LAG_TICKS, accel=.6) == (1., 0.)
  assert step(learner, LAG_TICKS + 1, measured=.4) == pytest.approx((1.001, 0.))
  assert step(learner, LAG_TICKS + 2, measured=.6) == pytest.approx((.999, 0.))


@pytest.mark.parametrize("kwargs", [dict(eligible=False), dict(speed=2.99), dict(measured=float("nan")), dict(pitch=float("nan")),
                                    dict(accel=1.), dict(pitch=.02)])
def test_discard_window_with_intermediate_disturbance(kwargs):
  learner = CrvGasLearner(1., 0.)
  for i in range(LAG_TICKS):
    step(learner, i)
  step(learner, LAG_TICKS, **kwargs)
  for i in range(LAG_TICKS + 1, 2 * LAG_TICKS + 1):
    assert step(learner, i, measured=0.) == (1., 0.)
  assert step(learner, 2 * LAG_TICKS + 1, measured=0.)[0] > 1.


def test_drop_old_feedback_on_clock_jump():
  learner = CrvGasLearner(1., 0.)
  for i in range(LAG_TICKS):
    step(learner, i)
  assert step(learner, LAG_TICKS + 5, measured=0.) == (1., 0.)
  assert len(learner.history) == 1
  assert step(learner, 0, measured=0.) == (1., 0.)
  assert len(learner.history) == 1


@pytest.mark.parametrize("accel,measured,end", [(1., 0., (1.15, 0.)), (1., 2., (.85, 0.)),
                                               (-.15, -.5, (1., .03)), (-.15, .2, (1., -.03)),
                                               (.05, -.5, (1., 0.)), (.8, .78, (1., 0.))])
def test_separate_coast_and_propulsion_with_bounded_adaptation(accel, measured, end):
  learner = CrvGasLearner(1., 0.)
  gas, alpha = 1., 0.
  for i in range(300):
    prev = gas
    gas, alpha = step(learner, i, accel, measured, gas=gas, alpha=alpha)
    assert abs(gas - prev) <= MAX_GAS_STEP + 1e-12
  assert (gas, alpha) == pytest.approx(end)


def drive(controller, count, *, start=0, accel=.5, speed=10., **kwargs):
  cc, cs = inputs(speed=speed, **kwargs)
  cs.out.standstill = speed == 0.
  cs.out.canValid = True
  cs.out.canTimeout = False
  controller.observe_orientation([0., 0., 0.])
  for i in range(start, start + count):
    controller.update(cc, cs, accel, i * TICK_NS)


@pytest.mark.parametrize("kwargs", [dict(gas=True), dict(brake=True), dict(active=False), dict(state="stopping"),
                                    dict(speed=0.), dict(speed=1.), dict(accel=-.5), dict(accel=2.)])
def test_overrides_stops_crawl_and_clipping_do_not_teach(controller, kwargs):
  drive(controller, 100, **kwargs)
  assert not controller.crv_learner.history
  assert controller.bosch_gas_factor == 1. and controller.gas_alpha == 0.


def test_no_learning_during_launch_or_ramp_then_resume(controller):
  drive(controller, 100, speed=0., state="stopping", accel=-1.)
  drive(controller, 12, start=100)
  assert not controller.crv_learner.history
  assert controller.gas > 0. and not controller.bosch_braking
  drive(controller, 100, start=112, speed=1., accel=1.)
  assert controller.bosch_gas_factor == 1.
  drive(controller, 100, start=212)
  assert controller.bosch_gas_factor > 1.


def test_crv_calibration_round_trip_does_not_move_original_bounds(controller, tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  path = str(tmp_path / "crv.json")
  legacy = FakeParams(.8, 1.2)
  original = legacy.values.copy()
  store = BoschLearningParams(legacy, controller, crv_path=path)
  drive(controller, 300)
  assert controller.bosch_gas_factor == pytest.approx(.92)
  controller.gas_alpha = -.02
  store.persist(6000)
  assert legacy.values == original and not (tmp_path / "legacy_alpha.json").exists()
  other = owner(CAR.HONDA_CRV_5G)
  reloaded = BoschLearningParams(legacy, other, crv_path=path)
  assert reloaded.saved == store.saved
  drive(other, 300)
  assert other.bosch_gas_factor == pytest.approx(.92)
  assert other.gas_alpha == -.02
  other.gas_alpha = -.01
  reloaded.persist(12000)
  assert json.loads((tmp_path / "crv.json").read_text())["alpha"] == -.01


@pytest.mark.parametrize("corrupt", ["{", "[]", '{"gas":1.5,"wind":1.2,"alpha":0}', '{"gas":1,"wind":NaN,"alpha":0}'])
def test_invalid_snapshot_falls_back_to_original(controller, tmp_path, corrupt):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  path = tmp_path / "crv.json"
  path.write_text(corrupt)
  controller.gas_alpha = .02
  saved = BoschLearningParams(FakeParams(1., .89), controller, crv_path=str(path))
  assert saved.saved == (1., .89, .02)


@pytest.mark.parametrize("invalid", ["canValid", "canTimeout", "standstill", "orientation"])
def test_invalid_samples_drop_history(controller, invalid):
  drive(controller, 40)
  assert controller.crv_learner.history
  cc, cs = inputs(speed=10.)
  cs.out.standstill = invalid == "standstill"
  cs.out.canValid = invalid != "canValid"
  cs.out.canTimeout = invalid == "canTimeout"
  if invalid == "orientation":
    controller.observe_orientation([])
  controller.update(cc, cs, .5, 40 * TICK_NS)
  assert not controller.crv_learner.history


def test_saturated_lookup_does_not_learn_even_below_accel_max(controller):
  controller.set_factors(2., 1.)
  drive(controller, 100, accel=1.2)
  assert controller.gas == 1600.
  assert controller.bosch_gas_factor == 2.
  assert not controller.crv_learner.history


def release(controller, *, stopped=True, from_stop=True):
  drive(controller, 100, speed=0. if stopped else 1., state="stopping" if from_stop else "pid", accel=-1.)
  cc, cs = inputs(speed=0. if stopped else 1.)
  cs.out.canValid, cs.out.canTimeout, cs.out.standstill = True, False, stopped
  return cc, cs


def test_sustained_departure_preserves_first_steps_and_both_limits(controller):
  from opendbc.car.honda.bosch_longitudinal import BOSCH_A_RELEASE_GAS_START, CRV_LAUNCH_SETTLE_S
  cc, cs = release(controller)
  previous = 0.
  legacy = 0.
  lookup = (1. + .2) * 1600 / 2.2
  for i in range(40):
    accel, gas, _, braking = controller.update(cc, cs, 1., (100 + i) * TICK_NS)
    edge = controller.brake_edge
    legacy = edge.limit_gas(min(lookup, legacy + 60.))
    assert not braking and accel == 1.
    assert previous <= gas <= min(previous + 60., edge.limit_gas(lookup)) + 1e-9
    if i == 0:
      assert gas == BOSCH_A_RELEASE_GAS_START
    if edge.release_s <= CRV_LAUNCH_SETTLE_S:
      assert gas == pytest.approx(legacy)
    if i == 8:
      assert gas > legacy
    previous = gas
  assert previous == pytest.approx(lookup)
  assert controller.crv_launch_ns is None and controller.bosch_gas_factor == 1.


@pytest.mark.parametrize("issue", ["stop", "brake", "gas", "invalid_can", "timeout", "pitch", "coast", "drop", "clock"])
def test_interruption_cancels_departure_and_cannot_resume_mid_ramp(controller, issue):
  cc, cs = release(controller)
  for i in range(6):
    controller.update(cc, cs, .6, (100 + i) * TICK_NS)
  assert controller.crv_launch_ns is not None
  cc.actuators.longControlState = "stopping" if issue == "stop" else "pid"
  cc.longActive = issue != "drop"
  cs.out.brakePressed = issue == "brake"
  cs.out.gasPressed = issue == "gas"
  cs.out.canValid = issue != "invalid_can"
  cs.out.canTimeout = issue == "timeout"
  if issue == "pitch":
    controller.observe_orientation([])
  target = -1. if issue == "stop" else (0. if issue == "coast" else .6)
  _, _, _, braking = controller.update(cc, cs, target, (116 if issue == "clock" else 106) * TICK_NS)
  assert controller.crv_launch_ns is None
  if issue == "stop":
    assert braking
    # A new departure after another stop gets a fresh release ramp.
    drive(controller, 1, speed=0., start=107, accel=.6)
    assert controller.gas == 35.
  else:
    drive(controller, 6, speed=0., start=107, accel=.6)
    assert controller.crv_launch_ns is None


@pytest.mark.parametrize("stopped,from_stop", [(False, True), (False, False), (True, False)])
def test_rolling_or_ordinary_brake_release_uses_original_ramp(controller, stopped, from_stop):
  cc, cs = release(controller, stopped=stopped, from_stop=from_stop)
  for i in range(30):
    prev = controller.bosch_last_gas
    _, gas, force, _ = controller.update(cc, cs, .8, (100 + i) * TICK_NS)
    lookup = (force + .2) * 1600 / 2.2
    assert gas == pytest.approx(controller.brake_edge.limit_gas(min(lookup, prev + 60.)))
    assert controller.crv_launch_ns is None


def test_reducing_request_returns_to_ordinary_ramp_even_before_a_stop(controller):
  cc, cs = release(controller)
  for i in range(8):
    controller.update(cc, cs, .8, (100 + i) * TICK_NS)
  assert controller.crv_launch_ns is not None
  before = controller.gas
  _, gas, _, _ = controller.update(cc, cs, .4, 108 * TICK_NS)
  assert controller.crv_launch_ns is None
  assert gas == pytest.approx(controller.brake_edge.limit_gas(min(.6 * 1600 / 2.2, before + 60.)))
  assert gas < before
  controller.update(cc, cs, .8, 109 * TICK_NS)
  assert controller.crv_launch_ns is None


def test_crv_standstill_breakaway_lifts_low_learned_gas_factor_and_tapers_to_learned(controller):
  controller.set_factors(0.53, 1.0)
  cc, cs = release(controller)
  # After the 0.25 s launch ramp finishes at standstill, gas uses the 0.85 breakaway floor, not 0.53.
  for i in range(20):
    _, gas_stop, _, _ = controller.update(cc, cs, 0.5, (100 + i) * TICK_NS)
  expected_stop = (0.5 * 0.85 + 0.2) * 1600 / 2.2
  assert gas_stop == pytest.approx(expected_stop, abs=1.0)
  # Once rolling at >= 1.5 m/s, gas uses the exact learned 0.53 factor.
  cs.out.vEgo = 2.0
  cs.out.standstill = False
  for i in range(20, 35):
    _, gas_roll, force_roll, _ = controller.update(cc, cs, 0.5, (100 + i) * TICK_NS)
  expected_roll = (force_roll * 0.53 + 0.2) * 1600 / 2.2
  assert gas_roll == pytest.approx(expected_roll, abs=1.0)
  assert controller.bosch_gas_factor == pytest.approx(0.53)
