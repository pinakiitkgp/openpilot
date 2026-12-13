"""ECON eco profile on the Civic Bosch positive accel request. Static / unit-test evidence only; nothing here is road evidence."""
from types import SimpleNamespace

import numpy as np

from opendbc.car import DT_CTRL, gen_empty_fingerprint, structs
from opendbc.car.honda import bosch_longitudinal as BL
from opendbc.car.honda.bosch_longitudinal import (ECON_ACCEL_RISE, ECON_ACCEL_SCALE, ECON_BLEND_S, ECON_LAUNCH_SCALE, ECON_SCALE_HI,
                                                  ECON_SCALE_LO, ECON_SCALE_MIN_V, ECON_SCALE_V_BLEND, EconAccelShaper)
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.tests import bosch_longitudinal_frozen_pre_econ_profile as FROZEN
from opendbc.car.honda.values import CAR, CarControllerParams

DT = 2 * DT_CTRL
LCS = structs.CarControl.Actuators.LongControlState


def make(module, identity=CAR.HONDA_CIVIC_BOSCH):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], True, False, False)
  c = module.BoschLongitudinal(cp, CarControllerParams(cp))
  c.observe_orientation((0.0, 0.0, 0.0))
  return c


def cc_cs(state, v, a=0.0, gas=False, brake=False, active=True, econ=None):
  cc = structs.CarControl(longActive=active)
  cc.actuators.longControlState = getattr(LCS, state)
  out = SimpleNamespace(vEgo=v, aEgo=a, gasPressed=gas, brakePressed=brake)
  cs = SimpleNamespace(out=out) if econ is None else SimpleNamespace(out=out, econ_on=econ)
  return cc, cs


def test_econ_off_is_bit_identical_to_the_frozen_head_code_over_a_long_varied_sequence():
  for econ_attr in (None, False):  # CarState without the attribute, and with it False
    new, old = make(BL), make(FROZEN)
    rng = np.random.default_rng(11)
    v, state = 0.0, "pid"
    n_launch = n_pos = 0
    for i in range(60000):
      if i % 900 == 0:
        v = float(rng.choice([0.0, 0.02, 0.5, 3.0, 7.0, 12.0, 25.0]))
      v = max(0.0, v + float(rng.normal(0, 0.04)))
      if i % 40 == 0:
        state = str(rng.choice(["pid", "pid", "stopping", "starting"]))
      accel = float(np.clip(rng.normal(0.3, 1.0), -3.5, 2.5))
      if i % 2000 < 200:
        accel = float(rng.uniform(0.0, 2.0))  # sustained positive stretches
      a = float(rng.normal(0, 0.4))
      gas, brake, active = bool(rng.random() < 0.01), bool(rng.random() < 0.01), bool(rng.random() > 0.01)
      pitch = 0.02 if i % 5000 < 2500 else -0.03
      for c in (new, old):
        c.observe_orientation((0.0, pitch, 0.0))
      cc, cs = cc_cs(state, v, a, gas, brake, active, econ_attr)
      out_new, out_old = new.update(cc, cs, accel), old.update(cc, cs, accel)
      assert out_new == out_old
      assert (new.civic_learner.raw_gasfactor, new.civic_learner.raw_windfactor, new.launch_learner.gain, new.launch_open,
              new.bosch_last_gas) == (old.civic_learner.raw_gasfactor, old.civic_learner.raw_windfactor,
                                      old.launch_learner.gain, old.launch_open, old.bosch_last_gas)
      n_launch += new.launch_open
      n_pos += out_new[0] > 0.1
    assert n_launch > 100 and n_pos > 1000  # the sequence reached the launch window and positive requests


def test_non_civic_cars_have_no_shaper():
  assert make(BL, CAR.HONDA_CRV_5G).econ_shaper is None and make(BL, CAR.HONDA_ACCORD).econ_shaper is None


def settle(sh, raw, v, econ=True, launch=False, n=60):
  out = None
  for _ in range(n):
    out = sh.update(raw, econ, v, launch, True)
  return out


def test_on_scales_positive_request_above_5_mps_and_not_below():
  for raw in (0.6, 1.0, 1.8, 2.5):
    assert abs(settle(EconAccelShaper(DT), raw, 20.0, n=200) - raw * ECON_ACCEL_SCALE) < 1e-9
    assert settle(EconAccelShaper(DT), raw, ECON_SCALE_MIN_V - 0.01, n=200) == raw  # at or below 5 m/s: unscaled (rise limit not binding)
  # speed edge is a ramp over ECON_SCALE_V_BLEND, not a step
  prev = None
  for v in np.linspace(ECON_SCALE_MIN_V - 1, ECON_SCALE_MIN_V + 2, 701):
    out = settle(EconAccelShaper(DT), 1.5, float(v), n=300)
    if prev is not None:
      assert abs(out - prev) < 0.003
    prev = out
  assert abs(settle(EconAccelShaper(DT), 1.5, ECON_SCALE_MIN_V + ECON_SCALE_V_BLEND, n=300) - 1.5 * ECON_ACCEL_SCALE) < 1e-9


def test_low_request_exemption_and_continuity_of_the_ceiling():
  for raw in (0.0, 0.05, 0.2, ECON_SCALE_LO):
    assert settle(EconAccelShaper(DT), raw, 20.0, n=200) == raw
  xs = np.linspace(0.0, 2.5, 2501)
  ys = [settle(EconAccelShaper(DT), float(x), 20.0, n=300) for x in xs]
  assert max(abs(b - a) for a, b in zip(ys, ys[1:])) < 0.0015  # no jump anywhere in the request
  assert all(b >= a for a, b in zip(ys, ys[1:]))  # and still monotonic: a bigger request never gives a smaller command
  assert abs(settle(EconAccelShaper(DT), ECON_SCALE_HI, 20.0, n=200) - ECON_SCALE_HI * ECON_ACCEL_SCALE) < 1e-9
  assert all(y <= x + 1e-12 for x, y in zip(xs, ys))  # never raises a request


def test_rise_limit_binds_when_on_and_falling_requests_are_free():
  sh = EconAccelShaper(DT)
  settle(sh, 0.0, 20.0)
  outs = [sh.update(2.0, True, 20.0, False, True) for _ in range(200)]
  # 0 -> 2.0 request: the command climbs at ECON_ACCEL_RISE until it reaches the scaled ceiling
  assert max(b - a for a, b in zip(outs, outs[1:])) <= ECON_ACCEL_RISE * DT + 1e-12
  assert abs(outs[0] - ECON_ACCEL_RISE * DT) < 1e-12 and abs(outs[-1] - 2.0 * ECON_ACCEL_SCALE) < 1e-12
  # falling: the command drops at once, no rate limit (also straight through zero into braking)
  assert sh.update(0.25, True, 20.0, False, True) == 0.25  # below ECON_SCALE_LO, so also unscaled
  assert sh.update(-1.5, True, 20.0, False, True) == -1.5
  # a request that is already below the existing command is not touched by the rise limit
  sh2 = EconAccelShaper(DT)
  settle(sh2, 1.2, 20.0)
  assert abs(sh2.update(0.9, True, 20.0, False, True) - 0.9 * ECON_ACCEL_SCALE) < 1e-12


def test_negative_and_braking_requests_are_identical_on_and_off():
  for raw in np.linspace(-3.5, 0.0, 351):
    assert settle(EconAccelShaper(DT), float(raw), 20.0, econ=True, n=200) == raw
  # release of a brake into gas: the command never sits below the request while negative, and positive starts from zero
  sh = EconAccelShaper(DT)
  settle(sh, -1.0, 20.0)
  first = sh.update(1.0, True, 20.0, False, True)
  assert 0.0 <= first <= ECON_ACCEL_RISE * DT + 1e-12


def run_pair(seq):
  """Run the full controller with ECON on and off on one input sequence; return both lists of (accel, gas, force, braking)."""
  res = {}
  for econ in (False, True):
    c = make(BL)
    res[econ] = []
    for state, v, a, req in seq:
      cc, cs = cc_cs(state, v, a, econ=econ)
      res[econ].append(c.update(cc, cs, req))
  return res


def test_full_controller_braking_is_identical_on_vs_off():
  rng = np.random.default_rng(5)
  seq = []
  for i in range(6000):
    v = 20.0 + 3 * np.sin(i / 400)
    req = float(np.clip(rng.normal(-0.9, 0.5), -3.5, -0.01))
    seq.append(("pid" if i % 700 < 600 else "stopping", float(v), float(rng.normal(-0.5, 0.2)), req))
  res = run_pair(seq)
  # accel, gas force and brake flag identical every tick (request <= 0 throughout). The gas value itself is not compared: the
  # pre-existing ECON-aware gas learner (8c4c16841b) swaps its per-ECON gas-factor slot with a 1 s ramp, which is not this change.
  assert [(a, f, b) for a, _, f, b in res[True]] == [(a, f, b) for a, _, f, b in res[False]]


def test_full_controller_on_lowers_a_hard_acceleration_and_never_raises_one():
  seq = [("pid", 20.0, 0.5, 1.6)] * 400
  res = run_pair(seq)
  assert abs(res[False][-1][0] - 1.6) < 1e-9
  assert abs(res[True][-1][0] - 1.6 * ECON_ACCEL_SCALE) < 1e-6
  assert all(on[0] <= off[0] + 1e-12 for on, off in zip(res[True], res[False]))
  assert res[True][-1][1] < res[False][-1][1]  # lower gas for the lower command


def test_switching_eases_with_no_step():
  c = make(BL)
  prev, worst = None, 0.0
  outs = []
  for i in range(900):
    econ = 200 <= i < 600  # off, on at tick 200, off again at tick 600
    cc, cs = cc_cs("pid", 20.0, 1.4, econ=econ)
    out = c.update(cc, cs, 1.6)[0]
    outs.append(out)
    if prev is not None:
      worst = max(worst, abs(out - prev))
    prev = out
  assert worst < 0.012  # 0.24 m/s^2 over 1 s, 50 Hz: about 0.005 per tick, with margin
  assert abs(outs[199] - 1.6) < 1e-9 and abs(outs[599] - 1.6 * ECON_ACCEL_SCALE) < 1e-6 and abs(outs[899] - 1.6) < 1e-9
  # the ease takes about ECON_BLEND_S
  n_ease = sum(1 for o in outs[200:400] if 1.6 * ECON_ACCEL_SCALE + 1e-6 < o < 1.6 - 1e-6)
  assert abs(n_ease * DT - ECON_BLEND_S) <= 3 * DT


def launch_run(econ, ticks=400, req=1.2, v_final=4.0, a_ego=0.0, gain0=None):
  c = make(BL)
  if gain0 is not None:
    c.launch_learner.gain = gain0
  outs = []
  for i in range(ticks):
    v = 0.0 if i < 100 else min(v_final, (i - 100) * DT * 1.0)
    cc, cs = cc_cs("pid" if i >= 20 else "stopping", v, a_ego, econ=econ)
    outs.append((c.update(cc, cs, req if i >= 20 else 0.0), c.launch_open))
  return c, outs


def test_launch_scale_softens_the_launch_command_only_while_the_window_is_open():
  c_off, off = launch_run(False)
  c_on, on = launch_run(True)
  assert any(o[1] for o in on)
  # inside the open window with the ease settled the command is exactly LAUNCH_SCALE of the request
  settled = [(a[0][0], b[0][0]) for a, b in zip(on, off) if a[1] and b[1]][100:200]
  assert settled and all(abs(x - ECON_LAUNCH_SCALE * y) < 1e-9 for x, y in settled)
  assert all(a[0][0] <= b[0][0] + 1e-12 for a, b in zip(on, off))
  # after the launch ends and the speed is low the command comes back to the full request, eased, with no step
  # (the planner's own 0 -> 1.2 jump at the stopping -> pid hand-over is identical in both runs and is not ECON's; ECON's share
  # is the on-minus-off difference, which must move gradually; the one tick that carries the planner's own 1.2 m/s^2 jump also carries
  # the ease reached during the standstill hold, about 0.03, so that tick is excluded)
  diff = [b[0][0] - a[0][0] for a, b in zip(on, off)]
  steps = [abs(y - x) for i, (x, y) in enumerate(zip(diff, diff[1:]), start=1) if i != 20]
  assert max(steps) < 0.012 and abs(diff[20] - diff[19]) < 0.04
  assert abs(on[-1][0][0] - 1.2) < 1e-9


def test_econ_cannot_move_the_launch_gain_learner():
  # a completed launch whose error would step the gain (achieved accel far below the request): learner must not learn with ECON on
  c_off, _ = launch_run(False, ticks=600, a_ego=0.0)
  c_on, _ = launch_run(True, ticks=600, a_ego=0.0)
  assert c_off.launch_learner.launches == 1 and c_off.launch_learner.gain != BL.LaunchGainLearner().gain  # ECON off still learns
  assert c_on.launch_learner.launches == 0 and c_on.launch_learner.gain == BL.LaunchGainLearner().gain
  # and one that ECON has just left (still easing out) does not learn either
  c = make(BL)
  for i in range(700):
    econ = i < 125  # ECON switches off after the vehicle moved, so its ease-out overlaps the learner's measured span
    v = 0.0 if i < 100 else min(4.0, (i - 100) * DT)
    cc, cs = cc_cs("pid" if i >= 20 else "stopping", v, 0.0, econ=econ)
    c.update(cc, cs, 1.2 if i >= 20 else 0.0)
  assert c.launch_learner.gain == BL.LaunchGainLearner().gain


def test_gas_learner_sees_the_command_actually_sent():
  c = make(BL)
  seen = []
  orig = c.civic_learner.update
  c.civic_learner.update = lambda accel_cmd, *a, **k: (seen.append(accel_cmd), orig(accel_cmd, *a, **k))[1]
  for _ in range(300):
    cc, cs = cc_cs("pid", 20.0, 1.0, econ=True)
    out = c.update(cc, cs, 1.6)
    assert seen[-1] == out[0]  # learner input == CAN accel
  assert abs(seen[-1] - 1.6 * ECON_ACCEL_SCALE) < 1e-6
