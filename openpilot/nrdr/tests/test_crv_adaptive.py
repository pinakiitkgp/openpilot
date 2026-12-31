"""Synthetic CR-V throttle response and Honda control path checks."""
from collections import deque
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.honda.bosch_longitudinal import get_honda_bosch_wind_brake_mps2
from opendbc.car.honda.crv_adaptive import CrvAdaptive, GAS, WIND, OFFSET, LIMITS, MAX_RATES, TICK_NS
from opendbc.car.honda.pbm_long import Mode
from opendbc.car.honda.tests.test_angleptm import packet
from opendbc.safety.tests.libsafety import libsafety_py
from openpilot.common.params import Params
from openpilot.nrdr.features.longitudinal.calibration import FACTOR_KEYS, identity, record, setup_pbm_learning
from openpilot.nrdr.features.longitudinal.pbm_tuning import ADAPTIVE_KEYS, ADAPTIVE_RESET_KEYS
from openpilot.nrdr.tests.test_pbm_advanced import configured


@pytest.fixture(params=[Mode.MVL, Mode.BOSCH_A])
def mode(request):
  return request.param


def controls():
  cc = structs.CarControl(enabled=True, longActive=True, orientationNED=[0., 0., 0.])
  cc.actuators.longControlState = 'pid'
  cs = SimpleNamespace(vEgo=15., aEgo=0., canValid=True, canTimeout=False, standstill=False, gasPressed=False, brakePressed=False)
  return cc, cs


def test_delayed_pulses(mode):
  ctrl = configured(mode).CC.pbm_controller
  cc, cs = controls()
  for lag in (0, 12, 22, 23, 24, 35):
    ctrl.adaptive = CrvAdaptive()
    for tick in range(1000):
      cmd = .6 if tick % 200 < 100 else 0.
      cs.aEgo = .6 if tick >= lag and (tick - lag) % 200 < 100 else 0.
      cs.vEgo = 15. + tick * .006
      ctrl.update(cc, SimpleNamespace(out=cs), cmd, tick * TICK_NS)
      assert ctrl.adaptive.factors == [1., 1., 0.]


@pytest.mark.parametrize("region,speed,cmd", [(GAS, 15., .45), (WIND, 30., 0.), (OFFSET, 15., .05)])
@pytest.mark.parametrize("sign", [1, -1])
def test_persistent_error_and_limits(region, speed, cmd, sign):
  cc, cs = controls()
  learner = CrvAdaptive()
  cs.vEgo = speed
  cs.aEgo = cmd - sign * .1
  steps = []
  for tick in range(1200):
    before = learner.factors.copy()
    learner.observe(tick * TICK_NS, cc, cs, cmd, cmd + .2, .2, 0., 300., 300., 1600., False)
    delta = sign * (learner.factors[region] - before[region])
    assert 0. <= delta <= .02 * MAX_RATES[region] + 1e-10
    assert all(v == before[i] for i, v in enumerate(learner.factors) if i != region)
    steps.append(delta)
  assert not any(steps[:35])
  assert steps[80] > steps[36] > 0.
  assert learner.factors[region] == LIMITS[region][int(sign > 0)]


@pytest.mark.parametrize("event", ["inactive", "disabled", "override", "gas", "brake", "braking", "stop", "crawl", "can",
                                   "timeout", "pitch", "nan", "gap", "repeat", "limit", "ramp", "standstill", "region"])
def test_interruption_requires_fresh_window(event):
  learner = CrvAdaptive()
  for tick in range(68):
    cc, cs = controls()
    time = tick * TICK_NS
    cmd, gas, requested, braking = .5, 500., 500., False
    if tick == 34:
      match event:
        case "inactive":
          cc.longActive = False
        case "disabled":
          cc.enabled = False
        case "override":
          cc.cruiseControl.override = True
        case "gas":
          cs.gasPressed = True
        case "brake":
          cs.brakePressed = True
        case "braking":
          braking = True
        case "stop":
          cc.actuators.longControlState = "stopping"
        case "crawl":
          cs.vEgo = 4.
        case "can":
          cs.canValid = False
        case "timeout":
          cs.canTimeout = True
        case "pitch":
          cc.orientationNED = []
        case "nan":
          cs.aEgo = float("nan")
        case "gap":
          time += 10 * TICK_NS
        case "repeat":
          time -= TICK_NS
        case "limit":
          gas = requested = 1600.
        case "ramp":
          gas = 60.
        case "standstill":
          cs.standstill = True
        case "region":
          cmd = 0.
    learner.observe(time, cc, cs, cmd, cmd + .2, .2, 0., gas, requested, 1600., braking)
  assert learner.factors == [1., 1., 0.]


@pytest.mark.parametrize("signal", ["pitch", "accel", "noise", "sign"])
def test_excursions_and_inconsistent_errors(signal):
  cc, cs = controls()
  learner = CrvAdaptive()
  for i in range(200):
    cc.orientationNED = [0., .02 if signal == "pitch" and i % 20 == 5 else 0., 0.]
    cmd = .8 if signal == "accel" and i % 20 == 5 else .5
    cs.aEgo = .48 if signal == "noise" else .7 if signal == "sign" and i % 2 else .3
    learner.observe(i * TICK_NS, cc, cs, cmd, cmd + .1, .1, 0., 400., 400., 1600., False)
  assert learner.factors == [1., 1., 0.]


def test_adaptive_persistence(mode, tmp_path):
  params = Params(str(tmp_path))
  toggle = ADAPTIVE_KEYS[mode]
  key = toggle + "Factors"

  def load(vin="1" * 17):
    ctrl = configured(mode, vin=vin).CC.pbm_controller
    save = setup_pbm_learning(ctrl, params)
    return ctrl, save

  original, save = load()
  assert original.adaptive is None
  original.set_factors(1.12, .9)
  save()
  old = params.get(FACTOR_KEYS[mode], block=True)
  params.put_bool(toggle, True, block=True)
  ctrl, save = load()
  assert ctrl.adaptive.factors == [1., 1., 0.]
  ctrl.adaptive.factors = [1.05, .91, -.04]
  save()
  saved = params.get(key, block=True)
  assert load()[0].adaptive.factors == ctrl.adaptive.factors
  assert load("2" * 17)[0].adaptive.factors == [1., 1., 0.]
  assert load("")[1] is None
  vehicle = dict(identity(ctrl.CP, mode), learner="pbm-adaptive")
  for bad in (dict(saved, digest="invalid"), record(vehicle, [1.5, 1., 0.]), record(vehicle, [1.1, 1.]), old):
    params.put(key, bad, block=True)
    assert load()[0].adaptive.factors == [1., 1., 0.]
  params.put(key, saved, block=True)
  params.put_bool(ADAPTIVE_RESET_KEYS[mode], True, block=True)
  params.put_bool(toggle, False, block=True)
  original, _ = load()
  assert original.adaptive is None
  assert (original.gasfactor if mode == Mode.MVL else original.bosch_gas_factor) == 1.12
  assert params.get(key) == saved
  params.put_bool(toggle, True, block=True)
  assert load()[0].adaptive.factors == [1., 1., 0.]
  assert params.get(key) is None and params.get(FACTOR_KEYS[mode]) == old


def test_adaptive_can_and_stop(mode, tmp_path):
  params = Params(str(tmp_path))
  params.put_bool(ADAPTIVE_KEYS[mode], True, block=True)
  ci = configured(mode)
  ci.update([])
  ctrl = ci.CC.pbm_controller
  setup_pbm_learning(ctrl, params)
  cc, _ = controls()
  cs = ci.CS.out
  cs.vEgo, cs.aEgo, cs.standstill = 15., .4, False
  cs.canValid, cs.canTimeout = True, False
  cfg = ci.CP.safetyConfigs[-1]
  safety = libsafety_py.libsafety
  safety.init_tests()
  assert cfg.safetyParam == 0x3003
  assert safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam) == 0
  gas = 0
  for i in range(600):
    cc.actuators.accel = .5
    if i == 300:
      assert ctrl.adaptive.factors[GAS] > 1.1
      assert (ctrl.gasfactor if mode == Mode.MVL else ctrl.bosch_gas_factor) == 1.
      cc.actuators.longControlState = "stopping"
    if i == 360:
      cc.actuators.longControlState = "pid"
    if i == 500:
      cc.longActive = cc.enabled = False
    _, packets = ci.apply(cc.as_reader(), structs.CarControlSP(), i * 10_000_000)
    if i % 2 == 0:
      msg, = [m for m in packets if m[0] == 0x1df]
      previous, gas = gas, int.from_bytes(msg[1][:2], "big", signed=True)
      assert gas <= max(previous, 0) + 60
      if 300 <= i < 360 or i >= 500:
        assert gas == -30000
        assert not ctrl.adaptive.history
      safety.set_controls_allowed(cc.enabled)
      assert safety.safety_tx_hook(packet(*msg))


@pytest.mark.parametrize("efficiency", [.8, .9, 1.15, 1.2])
def test_delayed_feedback_converges(mode, efficiency):
  # Fixed-speed synthetic plant. Each gas correction affects aEgo 23 samples later.
  cc, cs = controls()
  learner = CrvAdaptive()
  floor = 0. if mode == Mode.MVL else -.2
  cmd = .4
  drag = get_honda_bosch_wind_brake_mps2(cs.vEgo)
  force = cmd + drag
  history = deque([force] * 23)
  for tick in range(1000):
    lookup = learner.lookup(force, drag, floor, cs.vEgo)
    history.append(lookup)
    cs.aEgo = (history.popleft() - floor) * efficiency + floor - drag
    gas = (lookup - floor) / (2. - floor) * 1600
    learner.observe(tick * TICK_NS, cc, cs, cmd, force, drag, floor, gas, gas, 1600., False)
    if tick >= 350:
      assert abs(cmd - cs.aEgo) <= .03
    assert (cmd - cs.aEgo) * (1. - efficiency) >= 0.
  assert learner.factors[1:] == [1., 0.]


@pytest.mark.parametrize("floor", [0., -.2])
def test_crawl_and_zero_gas_anchor(floor):
  learner = CrvAdaptive()
  for bound in (0, 1):
    learner.factors = [limits[bound] for limits in LIMITS]
    for force in (floor - .01, floor, floor + .01, floor + .2):
      assert learner.lookup(force, .3, floor, 3.) == force
      lookup = learner.lookup(force, .3, floor, 15.)
      if force <= floor:
        assert lookup == force
      else:
        assert lookup > floor
