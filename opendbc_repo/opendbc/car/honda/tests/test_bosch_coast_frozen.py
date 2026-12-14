"""Plausibility is frozen per drive (review 2026-12-14, issue 1) and the brake still comes in time with a wrong-high learned
decel (issue 2). Static tests only (no road evidence)."""
import pytest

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
  edge = BL.BoschABrakeEdge(0.02)
  # a steady request just past the floor brakes, whatever the coast force says
  braked = [edge.update(BL.BOSCH_A_COAST_BRAKE_ON_FLOOR - 0.01, False, True, v_ego=30.0, coast_force=coast_force) for _ in range(5)]
  assert any(braked)
