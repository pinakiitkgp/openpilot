import json

import pytest

from opendbc.car.honda.bosch_gas_alpha import ALPHA_MAX, ALPHA_MIN, PATH_ENV
from opendbc.car.honda.bosch_longitudinal import BoschLongitudinal
from opendbc.car.honda.crv_gas_learner import (CrvGasLearner, DEFAULT_ALPHA, DEFAULT_GAS, DEFAULT_WIND,
                                               GAS_MAX, GAS_MIN, LAG_TICKS, MAX_ALPHA_STEP, MAX_GAS_STEP,
                                               MAX_WIND_STEP, Sample, TICK_NS, WIND_MAX, WIND_MIN)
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


def step(learner, tick, accel=0.5, measured=0.5, *, pitch=0., gas=1., wind=1., alpha=0., speed=10., wind_brake=0.05,
         eligible=True, force=None):
  sample = Sample(tick * TICK_NS, accel, accel if force is None else force, pitch, speed, wind_brake)
  return learner.update(sample, measured, eligible=eligible, gas=gas, wind=wind, alpha=alpha, min_force=-0.2)


def test_matches_past_request_and_never_fills_history_with_first_command():
  learner = CrvGasLearner()
  for i in range(LAG_TICKS):
    assert step(learner, i, measured=0.) == (1., 1., 0.)
  # Current command is higher, but the vehicle has delivered exactly what was requested 460 ms ago.
  assert step(learner, LAG_TICKS, accel=.6) == (1., 1., 0.)
  # Anchored lever at force=0.5, alpha=0.0, min_force=-0.2 is 0.7 -> 0.1 * 0.7 / 50 = 0.0014.
  assert step(learner, LAG_TICKS + 1, measured=.4) == pytest.approx((1.0014, 1., 0.))
  assert step(learner, LAG_TICKS + 2, measured=.6) == pytest.approx((.9986, 1., 0.))


@pytest.mark.parametrize("kwargs", [dict(eligible=False), dict(speed=2.99), dict(measured=float("nan")), dict(pitch=float("nan")),
                                    dict(accel=1.), dict(pitch=.02)])
def test_discard_window_with_intermediate_disturbance(kwargs):
  learner = CrvGasLearner()
  for i in range(LAG_TICKS):
    step(learner, i)
  step(learner, LAG_TICKS, **kwargs)
  for i in range(LAG_TICKS + 1, 2 * LAG_TICKS + 1):
    assert step(learner, i, measured=0.) == (1., 1., 0.)
  assert step(learner, 2 * LAG_TICKS + 1, measured=0.)[0] > 1.


def test_drop_old_feedback_on_clock_jump():
  learner = CrvGasLearner()
  for i in range(LAG_TICKS):
    step(learner, i)
  assert step(learner, LAG_TICKS + 5, measured=0.) == (1., 1., 0.)
  assert len(learner.history) == 1
  assert step(learner, 0, measured=0.) == (1., 1., 0.)
  assert len(learner.history) == 1


@pytest.mark.parametrize("accel,measured,speed,wb,force,end", [
  (1., 0., 10., 0.04, None, (GAS_MAX, 1., 0.)),
  (1., 2., 10., 0.04, None, (GAS_MIN, 1., 0.)),
  (-.15, -.5, 15., 0.07, 0.0, (1., 1., ALPHA_MAX)),
  (-.15, .2, 15., 0.07, 0.0, (1., 1., ALPHA_MIN)),
  (.0, -.5, 30., 0.25, 0.25, (1., WIND_MAX, 0.)),
  (.0, .5, 30., 0.25, 0.25, (1., WIND_MIN, 0.)),
  (.15, -.5, 10., 0.04, None, (1., 1., 0.)),   # deadzone between alpha (<=0.10) and gas (>0.20)
  (.8, .78, 10., 0.04, None, (1., 1., 0.)),    # inside error deadband
])
def test_separate_coast_wind_and_propulsion_with_bounded_adaptation(accel, measured, speed, wb, force, end):
  learner = CrvGasLearner()
  gas, wind, alpha = 1., 1., 0.
  for i in range(600):
    prev_g, prev_w, prev_a = gas, wind, alpha
    gas, wind, alpha = step(learner, i, accel, measured, gas=gas, wind=wind, alpha=alpha,
                            speed=speed, wind_brake=wb, force=force)
    assert abs(gas - prev_g) <= MAX_GAS_STEP + 1e-12
    assert abs(wind - prev_w) <= MAX_WIND_STEP + 1e-12
    assert abs(alpha - prev_a) <= MAX_ALPHA_STEP + 1e-12
  assert (gas, wind, alpha) == pytest.approx(end)


def test_city_coast_teaches_alpha_without_drifting_wind_factor(controller):
  # Reproduces route 000000c0 city coasting: aCmd=-0.18 with +0.9 deg mount pitch bias and v=18 m/s (~40 mph).
  controller.set_factors(0.77, 1.0)
  cc, cs = inputs(speed=18.0, measured=0.0)
  cs.out.standstill = False
  cs.out.canValid = True
  cs.out.canTimeout = False
  controller.observe_orientation([0.0, 0.015, 0.0])  # +0.86 deg pitch bias
  for i in range(400):
    controller.update(cc, cs, -0.18, i * TICK_NS)
  assert controller.bosch_wind_factor == pytest.approx(1.0)
  assert controller.bosch_gas_factor == pytest.approx(0.77)
  assert controller.gas_alpha < -0.10


def test_anchored_lookup_reaches_zero_smoothly_at_min_gas_for_any_gas_factor(controller):
  controller.set_factors(0.51, 1.0)
  cc, cs = inputs(speed=0.0)
  cs.out.standstill = True
  cs.out.canValid = True
  cs.out.canTimeout = False
  controller.observe_orientation([0.0, 0.0, 0.0])
  _, gas, force, braking = controller.update(cc, cs, -0.19, 0)
  assert force == pytest.approx(-0.19)
  assert not braking
  # Anchored at -0.2: (-0.19 + 0.20) * 0.51 * 1600 / 2.2 = 3.71 (legacy unanchored gave ~74 gas units).
  assert gas == pytest.approx(0.01 * 0.51 * 1600 / 2.2, abs=0.5)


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


def test_crv_calibration_round_trip_uses_v2_defaults_and_preserves_legacy_params(controller, tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  path = str(tmp_path / "crv_v2.json")
  legacy = FakeParams(.53, 1.2)
  original = legacy.values.copy()
  store = BoschLearningParams(legacy, controller, crv_path=path)
  # Fresh v2 start ignores stale legacy unanchored params and starts at clean defaults.
  assert store.saved == (DEFAULT_GAS, DEFAULT_WIND, DEFAULT_ALPHA)
  drive(controller, 400)
  assert controller.bosch_gas_factor == pytest.approx(GAS_MAX)
  controller.gas_alpha = -.12
  store.persist(6000)
  assert legacy.values == original and not (tmp_path / "legacy_alpha.json").exists()
  other = owner(CAR.HONDA_CRV_5G)
  reloaded = BoschLearningParams(legacy, other, crv_path=path)
  assert reloaded.saved == store.saved
  drive(other, 300)
  assert other.bosch_gas_factor == pytest.approx(GAS_MAX)
  assert other.gas_alpha == -.12
  other.gas_alpha = -.08
  reloaded.persist(12000)
  assert json.loads((tmp_path / "crv_v2.json").read_text())["alpha"] == -.08


@pytest.mark.parametrize("corrupt", ["{", "[]", '{"gas":1.5,"wind":1.0,"alpha":0}',
                                     '{"gas":0.8,"wind":0.39,"alpha":0}', '{"gas":1,"wind":NaN,"alpha":0}'])
def test_invalid_snapshot_falls_back_to_v2_defaults(controller, tmp_path, corrupt):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  path = tmp_path / "crv_v2.json"
  path.write_text(corrupt)
  controller.gas_alpha = .02
  saved = BoschLearningParams(FakeParams(.53, .89), controller, crv_path=str(path))
  assert saved.saved == (DEFAULT_GAS, DEFAULT_WIND, DEFAULT_ALPHA)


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
  # After the 0.24 s launch ramp finishes at standstill, anchored gas uses the 0.85 breakaway floor, not 0.53.
  for i in range(20):
    _, gas_stop, _, _ = controller.update(cc, cs, 0.5, (100 + i) * TICK_NS)
  expected_stop = ((0.5 + 0.2) * 0.85) * 1600 / 2.2
  assert gas_stop == pytest.approx(expected_stop, abs=1.0)
  # Once rolling at >= 1.5 m/s, anchored gas uses the exact learned 0.53 factor.
  cs.out.vEgo = 2.0
  cs.out.standstill = False
  for i in range(20, 35):
    _, gas_roll, force_roll, _ = controller.update(cc, cs, 0.5, (100 + i) * TICK_NS)
  expected_roll = ((force_roll + 0.2) * 0.53) * 1600 / 2.2
  assert gas_roll == pytest.approx(expected_roll, abs=1.0)
  assert controller.bosch_gas_factor == pytest.approx(0.53)


def test_crv_coast_withheld_gas_does_not_calibrate_throttle(controller):
  from opendbc.car.honda.bosch_coast_learner import TRUST_SAMPLES
  controller.coast_learner.load(0.21, 5.6e-5, TRUST_SAMPLES)
  controller.set_coast(True)
  drive(controller, 1, accel=-0.30, measured=-0.22)
  assert controller.coast_in and not controller.bosch_braking
  factors = controller.bosch_gas_factor, controller.bosch_wind_factor, controller.gas_alpha
  drive(controller, LAG_TICKS + 5, start=1, accel=0., measured=-0.22)
  assert controller.gas > 0. and controller.coast_withhold and not controller.bosch_braking
  assert not controller.crv_learner.history
  assert (controller.bosch_gas_factor, controller.bosch_wind_factor, controller.gas_alpha) == factors
  drive(controller, 50, start=LAG_TICKS + 6, accel=.5, measured=.1)
  assert not controller.coast_withhold and controller.bosch_gas_factor > factors[0]


def test_crv_coast_state_is_separate_from_v2_calibration(controller, tmp_path):
  from openpilot.starpilot.car.honda.longitudinal import BoschLearningParams
  from opendbc.car.honda.bosch_coast_learner import TRUST_SAMPLES
  path = tmp_path / "crv_v2.json"
  original = json.dumps({"gas": .91, "wind": 1.06, "alpha": -.03})
  path.write_text(original)
  params = FakeParams(.53, 1.2)
  store = BoschLearningParams(params, controller, crv_path=str(path))
  controller.set_coast(True)
  controller.coast_learner.load(.21, 5.6e-5, TRUST_SAMPLES)
  for frame in (6000, 6100, 6200, 6300, 6400):
    store.persist(frame)
  assert path.read_text() == original
  assert "HondaLaunchGain" not in params.values
  other = owner(CAR.HONDA_CRV_5G)
  restored = BoschLearningParams(params, other, crv_path=str(path))
  other.set_coast(True)
  assert restored.saved == (.91, 1.06, -.03)
  assert other.coast_learner.active and other.coast_learner.state() == pytest.approx(controller.coast_learner.state())
