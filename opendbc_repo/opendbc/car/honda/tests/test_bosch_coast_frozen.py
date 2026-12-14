"""Plausibility is frozen per drive (review 2026-12-14, issue 1) and the brake still comes in time with a wrong-high learned
decel (issue 2). Static tests only (no road evidence)."""
import math

import pytest

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY

from opendbc.car.honda import bosch_coast_learner as BCL
from opendbc.car.honda import bosch_longitudinal as BL
from opendbc.car.honda.bosch_coast_learner import CivicCoastLearner
from opendbc.car.honda.tests.test_bosch_coast import make as make_t
from opendbc.car.honda.tests.test_bosch_coast_softstart import DT, frame, make

COAST_ACCEL = -0.3
FRAME_DT = 2 * 0.01  # the controller runs every other 100 Hz frame


def test_plausible_fit_drifting_implausible_mid_drive_does_not_toggle_coast():
  controller = make()
  cc, cs = frame(v=20.0)
  ln = controller.coast_learner
  assert ln.active and ln.fit_plausible()
  states = []
  for i in range(200):
    if i == 50:  # the learner drifts across the line (T(32) above decel_max, and a negative c2)
      ln._tl, ln._th = 0.40, 0.30
      assert not ln.fit_plausible()
    controller.update(cc, cs, COAST_ACCEL)
    states.append((controller.coast_in, controller._coast_decel(20.0) is not None))
  assert all(s == (True, True) for s in states)
  assert ln.active


def test_implausible_fit_drifting_plausible_mid_drive_stays_off_until_the_next_drive():
  controller = make_t(trusted=False)
  ln = controller.coast_learner
  ln.load(0.3773, -1.9342e-4, 1584)
  controller.set_coast(True)
  assert not ln.active
  cc, cs = frame()
  for i in range(200):
    if i == 50:
      ln._tl, ln._th = 0.22, 0.45
      assert ln.fit_plausible()
    controller.update(cc, cs, COAST_ACCEL)
    assert not controller.coast_in and controller._coast_decel(15.0) is None
  # the next drive: load() decides again, from the stored state
  ln.load(*ln.state())
  assert ln.active


def test_untrusted_learner_that_becomes_trusted_mid_drive_stays_off():
  controller = make_t(trusted=False)
  ln = controller.coast_learner
  ln.load(BCL.DEFAULT_C0, BCL.DEFAULT_C2, BCL.TRUST_SAMPLES - 1)
  controller.set_coast(True)
  ln.samples = BCL.TRUST_SAMPLES + 5
  assert ln.trusted and ln.fit_plausible() and not ln.active
  cc, cs = frame()
  for _ in range(50):
    controller.update(cc, cs, COAST_ACCEL)
    assert not controller.coast_in


def test_real_learning_drift_keeps_the_decision_and_the_model_updates():
  ln = CivicCoastLearner(DT)
  ln.load(BCL.DEFAULT_C0, BCL.DEFAULT_C2, BCL.TRUST_SAMPLES)
  assert ln.active
  before = ln.model_decel(20.0)
  for _ in range(4000):  # a long run of high measured decel (0.9 m/s^2) pulls the fit out of the plausible range
    ln.update(20.0, -0.5, 0.0, True, 0.0, True, True)
  assert ln.model_decel(20.0) != before
  assert ln.active and ln.coast_decel(20.0) is not None


# --- issue 2: wrong-high learned T(32) = 0.55 while the real decel is 0.40 ---
REAL_DECEL = 0.40


def _time_to_brake(coast, ramp_jerk, v=30.0):
  """A lead-closing request ramp (-0.2 down at ramp_jerk m/s^3) at v. Returns (s to the first brake request, the request then,
  s from the request passing the real decel -REAL_DECEL to the brake request)."""
  controller = make(coast=coast)
  if coast:
    ln = controller.coast_learner
    c2 = (0.549 - 0.25) / (32.0 ** 2 - 8.0 ** 2)  # T(8) 0.25, T(32) 0.549: wrong-high; the real decel is REAL_DECEL
    ln.load(0.25 - c2 * 64.0, c2, BCL.TRUST_SAMPLES)
    assert ln.active
  cc, cs = frame(v=v, a_ego=-REAL_DECEL)
  for _ in range(20):
    controller.update(cc, cs, -0.2)
  t, req, t_cross = 0.0, -0.2, None
  while req > -1.5:
    req -= ramp_jerk * FRAME_DT
    t += FRAME_DT
    if t_cross is None and req <= -REAL_DECEL:
      t_cross = t
    if controller.update(cc, cs, req)[3]:
      return t, req, max(0.0, t - (t_cross if t_cross is not None else t))
  raise AssertionError("no brake request")


@pytest.mark.parametrize("jerk", (0.5, 1.0, 2.0))
def test_wrong_high_learned_decel_still_brakes_once_the_request_passes_the_real_decel(jerk):
  base_t, base_req, _ = _time_to_brake(False, jerk)
  fix_t, fix_req, late = _time_to_brake(True, jerk)
  print(f"jerk {jerk}: base {base_t:.2f}s at {base_req:.2f}, coast {fix_t:.2f}s at {fix_req:.2f}, delay vs base {fix_t - base_t:.2f}s,"
        f" brake {late:.2f}s after the request passed -{REAL_DECEL}")
  # the car already slows at REAL_DECEL, so a request that is not harder than that is met by the coast; the brake must be in by
  # the time the request is 0.1 m/s^2 harder than what the car does anyway (stock threshold -0.24 plus a 0.26 margin)
  assert fix_req >= -0.5 and late <= 0.3


# --- issue 8: a steady request of -0.6 at highway speed must brake even with a wrong-high learned T(32) = 0.549 ---
@pytest.mark.parametrize("v", (25.0, 30.0))
def test_steady_minus_0_6_brakes_at_highway_speed_with_wrong_high_decel(v):
  controller = make(coast=True)
  ln = controller.coast_learner
  c2 = (0.549 - 0.25) / (32.0 ** 2 - 8.0 ** 2)
  ln.load(0.25 - c2 * 64.0, c2, BCL.TRUST_SAMPLES)
  assert ln.active
  cc, cs = frame(v=v, a_ego=-REAL_DECEL)
  ticks = [controller.update(cc, cs, -0.6)[3] for _ in range(10)]
  print(f"v {v}: brake request on ticks {ticks}, accel out {controller.accel:.3f}")
  assert ticks[0]  # fires on the first tick of the steady request (no ramp in the way)
  assert controller.accel <= -0.5


def test_worst_case_brake_on_force_is_above_minus_0_55_so_a_steady_minus_0_6_never_sits_unbraked():
  """Worst case over the allowed range: T at decel_max(v) (the clamp), wind factor at its 0.6 floor, v 8..40. brake_on =
  min(-0.20, coast_force - 0.15) with coast_force = -T + wind(v) * wf. The wind term lifts it; it is about -0.545 at 20 m/s."""
  import numpy as np
  worst = 0.0
  for v in np.linspace(8.0, 40.0, 161):
    coast_force = BL.get_honda_bosch_coast_force(float(v), 0.6, BCL.decel_max(float(v)))
    worst = min(worst, min(BL.BOSCH_A_BRAKE_FORCE_ON, coast_force - BL.BOSCH_A_COAST_BRAKE_MARGIN))
  print(f"worst brake_on force {worst:.3f}")
  assert worst > -0.55


@pytest.mark.parametrize("coast_force", [-0.2, -0.45, -0.55, -0.8])
def test_brake_on_never_below_the_floor_and_release_stays_above_on(coast_force):
  # first tick of a fresh edge: a request just past the floor brakes whatever the coast force says (force == request here)
  assert BL.BoschABrakeEdge(0.02).update(BL.BOSCH_A_COAST_BRAKE_ON_FLOOR - 0.01, False, True, v_ego=30.0, coast_force=coast_force)
  # and a request above the floor does not brake when the coast force is at or below it
  if coast_force <= BL.BOSCH_A_COAST_BRAKE_ON_FLOOR:
    assert not BL.BoschABrakeEdge(0.02).update(BL.BOSCH_A_COAST_BRAKE_ON_FLOOR + 0.01, False, True, v_ego=30.0, coast_force=coast_force)
  # release > on is asserted over a grid in test_release_above_on_and_never_above_the_stock_release


def _first_tick(request, force_offset=0.0, hill=0.0, coast_force=-0.8, v=30.0):
  """One fresh edge, one tick; the force is built the way the controller builds it (request + hill + offset)."""
  return BL.BoschABrakeEdge(0.02).update(request + hill + force_offset, False, True, v_ego=v, accel=request, coast_force=coast_force,
                                         force_offset=force_offset, hill_brake=hill)


def test_floor_is_in_request_space_with_the_flat_coast_shift():
  shift = BL.CIVIC_FLAT_COAST_SHIFT
  assert _first_tick(-0.501, shift)          # a request past -0.50 brakes on the first tick
  assert not _first_tick(-0.49, shift)       # -0.49 never does
  assert not _first_tick(-0.499, shift)
  assert not any(_first_tick(r / 1000.0, shift) for r in range(-499, 0))


def test_floor_is_in_request_space_with_hill():
  assert _first_tick(-0.501, 0.0, 0.1) and not _first_tick(-0.49, 0.0, 0.1)
  assert not any(_first_tick(r / 1000.0, 0.0, 0.1) for r in range(-499, 0))


def test_downhill_brakes_by_minus_0_40():
  assert _first_tick(-0.401, 0.0, -0.1) and not _first_tick(-0.399, 0.0, -0.1)


def test_steep_uphill_never_brakes_later_than_the_stock_threshold():
  hill = 0.4
  floor_cap = BL.BOSCH_A_BRAKE_FORCE_ON
  e = BL.BoschABrakeEdge(0.02)
  # force just below stock brake_on brakes, force at stock brake_on does not: the floor is capped, never higher than stock
  assert e.update(floor_cap - 0.001, False, True, v_ego=30.0, accel=-0.6, coast_force=-0.8, force_offset=0.037, hill_brake=hill)
  e = BL.BoschABrakeEdge(0.02)
  assert not e.update(floor_cap, False, True, v_ego=30.0, accel=-0.6, coast_force=-0.8, force_offset=0.037, hill_brake=hill)
  # stock edge (no coast force) agrees on the very same force
  for f in (floor_cap - 0.001, floor_cap):
    assert BL.BoschABrakeEdge(0.02).update(f, False, True, v_ego=30.0) == \
      BL.BoschABrakeEdge(0.02).update(f, False, True, v_ego=30.0, coast_force=-0.8, force_offset=0.037, hill_brake=hill)


@pytest.mark.parametrize("hill", (0.0, 0.1, 0.4, -0.1))
@pytest.mark.parametrize("coast_force", (-0.2, -0.45, -0.8))
def test_release_above_on_and_never_above_the_stock_release(hill, coast_force):
  """release > on always, release <= BOSCH_BRAKE_FORCE_RELEASE, on <= BOSCH_A_BRAKE_FORCE_ON: probed by first-tick on and a
  held brake past its minimum hold."""
  def on_point():
    return max((f for f in (x / 1000.0 for x in range(-1000, 100)) if BL.BoschABrakeEdge(0.02).update(
      f, False, True, v_ego=30.0, coast_force=coast_force, force_offset=0.037, hill_brake=hill)), default=None)
  on = on_point()
  assert on is not None and on < BL.BOSCH_A_BRAKE_FORCE_ON + 1e-9

  def release_point():
    for f in (x / 1000.0 for x in range(-1000, 100)):
      e = BL.BoschABrakeEdge(0.02)
      for _ in range(int(BL.BOSCH_A_BRAKE_MIN_HOLD_S / 0.02) + 5):
        e.update(-2.0, False, True, v_ego=30.0, coast_force=coast_force, force_offset=0.037, hill_brake=hill)
      if not e.update(f, False, True, v_ego=30.0, coast_force=coast_force, force_offset=0.037, hill_brake=hill):
        return f
  release = release_point()
  assert release is not None and release > on and release <= BL.BOSCH_BRAKE_FORCE_RELEASE + 1e-9


@pytest.mark.parametrize("force", (-0.9, -0.5, -0.3, -0.19, 0.0))
def test_coast_force_none_ignores_force_offset_and_hill(force):
  base = BL.BoschABrakeEdge(0.02)
  other = BL.BoschABrakeEdge(0.02)
  for f in (force, force + 0.05, -0.01, force):
    assert base.update(f, False, True, v_ego=30.0) == other.update(f, False, True, v_ego=30.0, force_offset=0.5, hill_brake=0.9)
    assert (base.braking, base.hold_s, base.release_s) == (other.braking, other.hold_s, other.release_s)


# --- wiring through BoschLongitudinal ---
def _wrong_high(controller):
  """A fit far above the real decel (0.9 against ~0.25), past what the plausibility clamp allows: the coast force then sits well
  below the floor, so the floor is what decides (the fit pinned in make() is replaced, not learned)."""
  controller._coast_decel = lambda v: 0.9


def _spy(monkeypatch):
  calls = []
  real = BL.BoschABrakeEdge.update

  def spy(self, *a, **k):
    calls.append((a, k))
    return real(self, *a, **k)
  monkeypatch.setattr(BL.BoschABrakeEdge, "update", spy)
  return calls


def test_civic_flat_25ms_brakes_on_the_first_tick_with_request_at_minus_0_5(monkeypatch):
  calls = _spy(monkeypatch)
  results = {}
  for request in (-0.49, -0.499, -0.501, -0.6):
    controller = make(coast=True)
    _wrong_high(controller)
    cc, cs = frame(v=25.0, a_ego=-REAL_DECEL)
    results[request] = controller.update(cc, cs, request)[3]
  assert results == {-0.49: False, -0.499: False, -0.501: True, -0.6: True}
  assert len(calls) == 4
  for a, _ in calls:  # the values passed are the terms of gas_pedal_force: offset = the Civic shift (wind zeroed), hill 0
    assert a[6] == BL.CIVIC_FLAT_COAST_SHIFT and a[7] == 0.0


@pytest.mark.parametrize("identity", (BL.CAR.HONDA_CIVIC_BOSCH, BL.CAR.HONDA_CRV_5G))
@pytest.mark.parametrize("pitch", (0.0, 0.03, -0.03))
def test_values_passed_to_the_edge_are_the_terms_of_gas_pedal_force(monkeypatch, identity, pitch):
  calls = _spy(monkeypatch)
  controller = make(identity=identity, coast=True, pitch=pitch)
  cc, cs = frame(v=25.0, a_ego=-0.3)
  accel, _, force, _ = controller.update(cc, cs, -0.6)
  assert len(calls) == 1
  a, k = calls[0]
  assert not k
  edge_force, offset, hill = a[0], a[6], a[7]
  assert edge_force == force
  assert hill == math.sin(pitch) * ACCELERATION_DUE_TO_GRAVITY
  assert force == accel + hill + offset
  if identity == BL.CAR.HONDA_CIVIC_BOSCH:
    assert offset == BL.CIVIC_FLAT_COAST_SHIFT  # wind term zeroed at v >= 8
  else:  # CR-V 5G: its own wind term, no flat-coast shift
    assert offset == BL.get_honda_bosch_wind_brake_mps2(25.0) * controller.civic_learner.windfactor and offset > 0.0
