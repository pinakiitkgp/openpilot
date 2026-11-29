"""Protocol v3 override smoothing and its curve safety (11-28; owner's CR-V A220 0x0E drives 00000022, 26 and 2f).

Pure-logic tests of modified_eps (release hysteresis, self-centering unwind) and clarity_angle_mode (pre-yield ease,
straight-road handback stretch, resume rate). The rule they guard: none of these may leave the car with less steering in a
curve than the branch had before, and a driver who lets go mid-curve gets steering back quickly."""
import numpy as np
import pytest

from opendbc.car import DT_CTRL
from opendbc.car.honda import clarity_angle_mode as C
from opendbc.car.honda import modified_eps as M

THR = 1560.0   # CR-V press threshold near center: Driver Override Threshold 2000 x angle_mode_threshold 0.78


def safe_b():
  return M.SteeringPressedHysteresis(M.ANGLE_V3_RELEASE_HOLD_S, M.ANGLE_V3_RELEASE_FRACTION, M.ANGLE_V3_RELEASE_MAX_LOW_TORQUE_WAIT_S)


def rate_gate(v, angle):
  hw = v >= M.ANGLE_V3_RELEASE_HW_SPEED_MS and abs(angle) < M.ANGLE_V3_RELEASE_HW_MAX_ANGLE_DEG
  return M.ANGLE_V3_RELEASE_HW_MAX_RACK_RATE_DEG_S if hw else M.ANGLE_V3_RELEASE_MAX_RACK_RATE_DEG_S


def let_go_mid_curve(v, angle0, unwind_deg_s, use_unwind=True):
  """Driver presses, then lets go; the wheel self-centers. Returns (s with steering off, deg lost before op is back)."""
  h = safe_b()
  assert h.update(2500.0, THR)
  angle, t = angle0, 0.0
  while h.pressed and t < 3.0:
    rate = -np.sign(angle) * unwind_deg_s if abs(angle) > 0.5 else 0.0
    h.update(40.0, THR, rate_allowed=abs(rate) < rate_gate(v, angle),
             unwinding=use_unwind and M.angle_v3_unwinding(angle, rate))
    angle += rate * DT_CTRL
    t += DT_CTRL
  return t, abs(angle0 - angle)


# --- curve safety: letting go mid-curve ---

def test_unwind_detector():
  assert M.angle_v3_unwinding(30.0, -20.0) and M.angle_v3_unwinding(-6.0, 9.0)
  assert not M.angle_v3_unwinding(30.0, 20.0)       # winding further into the turn: the driver steering
  assert not M.angle_v3_unwinding(1.0, -20.0)       # at center: nothing to lose
  assert not M.angle_v3_unwinding(30.0, -1.0)       # barely moving
  assert not M.angle_v3_unwinding(None, None) and not M.angle_v3_unwinding(30.0, None)


@pytest.mark.parametrize("v,angle0,unwind", [(8.0, 90.0, 60.0), (10.0, 30.0, 30.0), (30.0, 6.0, 12.0), (30.0, 3.0, 5.0)])
def test_letting_go_mid_curve_hands_steering_back_quickly(v, angle0, unwind):
  before_t, before_lost = let_go_mid_curve(v, angle0, unwind, use_unwind=False)
  t, lost = let_go_mid_curve(v, angle0, unwind)
  # never later than Safe B's own hold, and never worse than before; a wheel that reaches center inside the window just
  # gets the normal 0.30 s hold
  assert t <= max(M.ANGLE_V3_UNWIND_LOW_TORQUE_S, M.ANGLE_V3_RELEASE_HOLD_S) + DT_CTRL
  assert t <= before_t + 1e-9 and lost <= before_lost + 1e-9
  if angle0 >= 6.0:                                          # the case the audit found: 0.74 s off
    assert before_t > 0.7
    assert t <= M.ANGLE_V3_UNWIND_LOW_TORQUE_S + DT_CTRL and lost < 0.6 * before_lost


def test_winding_into_a_turn_still_waits_for_the_rack():
  # moving away from center is the driver still steering: Safe B's rate gate and timeout are unchanged
  h = safe_b()
  h.update(2500.0, THR)
  frames = 0
  while h.update(40.0, THR, rate_allowed=False, unwinding=M.angle_v3_unwinding(30.0, 40.0)) and frames < 300:
    frames += 1
  assert frames * DT_CTRL == pytest.approx(M.ANGLE_V3_RELEASE_MAX_LOW_TORQUE_WAIT_S + M.ANGLE_V3_RELEASE_HOLD_S - DT_CTRL, abs=0.02)


def upsample(trace):
  """10 Hz qlog rows -> 100 Hz (sample held); rate from the 100 ms angle steps."""
  out = []
  for (a0, _), (a1, tq) in zip(trace, trace[1:], strict=False):
    out += [(a1, (a1 - a0) / 0.1, tq)] * 10
  return out


# route 0000002f segment 18, 1.5-3.0 s: a counter-steer at the end of a lane change (|wheel| deg, torque)
ROUTE_2F_SEG18 = [(-7.5, 460), (-8.1, 1849), (-4.0, 244), (1.5, 1671), (0.7, -433), (0.2, -367), (0.0, -640), (-0.6, -896),
                  (-0.8, -2017), (-1.2, -1863), (-2.7, -1921), (-2.5, -640), (-2.7, -1955), (-2.8, -1978), (-3.7, -2427),
                  (-4.1, -2171)]


@pytest.mark.parametrize("curve_hold", [None, M.ANGLE_V3_CURVE_RELEASE_HOLD_S])
def test_counter_steer_zero_crossings_stay_bridged(curve_hold):
  # the old 0.4 / 0.1 s release let op back in for 0.1 s here (logged); Safe B bridges it, and the unwind rule and the
  # curve hold (a lane change can read as a curve on the yaw rate) must too
  h = safe_b()
  pressed = []
  for angle, rate, tq in upsample(ROUTE_2F_SEG18):
    pressed.append(h.update(tq, THR, rate_allowed=abs(rate) < rate_gate(31.8, angle), unwinding=M.angle_v3_unwinding(angle, rate),
                            release_hold_s=curve_hold))
  first = pressed.index(True)
  assert all(pressed[first:])


def test_default_hysteresis_unchanged():
  # unwinding defaults to False: the plain press detector and existing callers see no change
  h = M.SteeringPressedHysteresis()
  assert h.update(2500.0, 2000.0)
  states = [h.update(0.0, 2000.0) for _ in range(12)]
  assert states.index(False) == round(M.RELEASE_HOLD_S / DT_CTRL) - 1


# --- pre-yield ease ---

def test_pre_yield_effort_shape():
  assert C.pre_yield_effort(0.0, THR, 0.0, 0.0) == 1.0
  assert C.pre_yield_effort((C.PRE_YIELD_START_FRACTION - 0.01) * THR, THR, 0.0, 0.0) == 1.0
  assert C.pre_yield_effort(THR, THR, 0.0, 0.0) == pytest.approx(C.PRE_YIELD_MIN_EFFORT)
  assert C.pre_yield_effort(-THR, THR, -3.0, 0.0) == pytest.approx(C.PRE_YIELD_MIN_EFFORT)   # either direction
  eff = [C.pre_yield_effort(f * THR, THR, 2.0, 0.0) for f in np.linspace(0.0, 1.2, 50)]
  assert all(b <= a + 1e-12 for a, b in zip(eff, eff[1:], strict=False)) and min(eff) >= C.PRE_YIELD_MIN_EFFORT
  assert C.pre_yield_effort(THR, 0.0, 0.0, 0.0) == 1.0    # no threshold (not protocol v3): off


@pytest.mark.parametrize("angle", [15.0, 30.0, 90.0, -45.0])
def test_pre_yield_effort_never_acts_in_a_curve(angle):
  for f in (0.6, 0.8, 1.0, 1.5):
    assert C.pre_yield_effort(f * THR, THR, angle, 0.0) == 1.0


def test_pre_yield_hands_off_torque_barely_eases():
  # route 000000ea hands-off p99.9 at 0-5 deg: 991 -> a rare frame at 0.81 effort, never in a curve
  assert C.pre_yield_effort(991.0, THR, 3.0, 0.0) >= 0.8
  assert C.pre_yield_effort(0.49 * THR, THR, 0.0, 0.0) == 1.0


def run_sender(steps, v=20.0, **kw):
  s = C.AngleModeSender()
  s.linear = True
  out = []
  wheel = 0.0
  for i in range(steps):
    target = 8.0 * np.sin(i * 0.02)
    raw, _, _ = s.update(True, target, wheel, v, True, 0.0, 1.25, **kw)
    out.append(raw)
    wheel = s.out_angle
  return out


def test_effort_scale_one_is_identical():
  assert run_sender(400) == run_sender(400, effort_scale=1.0)


def test_eased_output_moves_toward_the_wheel_only_step_limited():
  s = C.AngleModeSender()
  s.linear = True
  for _ in range(300):
    s.update(True, 5.0, 5.0, 20.0, True, 0.0, 1.25)
  prev = s.out_angle
  step = C._follow_step(s, 20.0)
  for _ in range(30):   # the driver holds the wheel 3 deg off the plan at the threshold
    s.update(True, 5.0, 2.0, 20.0, True, 0.0, 1.25, effort_scale=C.PRE_YIELD_MIN_EFFORT)
    assert abs(s.out_angle - prev) <= step + 1e-9
    prev = s.out_angle
  assert s.out_angle == pytest.approx(2.0 + C.PRE_YIELD_MIN_EFFORT * 3.0, abs=0.05)


# --- straight-road handback return cap ---

def handback_run(cap_on, v=17.9, plan=-2.1, wheel0=1.8, lat=0.0, t_s=0.7, lat_after=None):
  """A v3 release as CarController runs it: YIELD frames (sender_follow), then DRIVE with the return cap latched open-only.
  The wheel follows the sent angle (stiff EPS loop, the logged behaviour). Returns (travel toward plan, final wheel)."""
  s = C.AngleModeSender()
  s.linear = True
  s.update(True, plan, plan, v, True, 0.0, 1.25)
  for _ in range(20):
    C.sender_follow(s, wheel0, 0.0, v)
  gap = abs(wheel0 - plan)
  cap = C.handback_rate_cap(v, 0.0, lat, gap, True) if cap_on else 0.0
  wheel, t = wheel0, 0.0
  for i in range(int(t_s / DT_CTRL)):
    la = lat if lat_after is None or i < 20 else lat_after
    t += DT_CTRL
    if cap > 0.0:
      c = C.handback_rate_cap(v, t, la, gap, True)
      cap = 0.0 if c <= 0.0 else max(cap, c)
    s.update(True, plan, wheel, v, True, 0.0, C.handback_fade_s(1.25, la), handback_rate_deg_s=cap)
    wheel = s.out_angle
  return abs(wheel - wheel0), wheel


def test_handback_cap_shape():
  for v in (5.0, 10.0, 18.0, 30.0):
    caps = [C.handback_rate_cap(v, t, 0.0, 3.0, True) for t in np.arange(0.0, C.HANDBACK_RAMP_S, 0.1)]
    assert all(c > 0.0 for c in caps) and all(b >= a - 1e-9 for a, b in zip(caps, caps[1:], strict=False))
    assert C.handback_rate_cap(v, C.HANDBACK_RAMP_S, 0.0, 3.0, True) == 0.0          # open after the ramp
  assert C.handback_rate_cap(18.0, 0.0, 0.0, 0.0, True) < C.handback_rate_cap(10.0, 0.0, 0.0, 0.0, True)   # jerk-based
  assert C.handback_rate_cap(30.0, 0.0, 0.0, 6.0, True) >= 6.0 / C.HANDBACK_MAX_RETURN_S - 1e-9           # gap floor


@pytest.mark.parametrize("lat", [0.6, 1.0, 2.0, float("inf")])
def test_handback_cap_never_in_a_curve(lat):
  for v in (5.0, 18.0, 30.0):
    assert C.handback_rate_cap(v, 0.0, lat, 4.0, True) == 0.0
  assert handback_run(True, lat=lat) == handback_run(False, lat=lat)                # identical to no cap


def test_handback_cap_softens_route_33_pullback():
  # route 00000033 seg 8, 1.3 s: released at +1.8 deg with the plan at -2.1 deg, 40 mph; openpilot walked it ~4 deg in
  # 0.7 s and the driver pressed again 1.2 s later
  base, _ = handback_run(False)
  capped, _ = handback_run(True)
  assert base > 3.8 and capped < 0.65 * base                                        # ~2.4 of the 3.9 deg in 0.7 s
  _, end = handback_run(True, t_s=2.0)
  assert end == pytest.approx(-2.1, abs=0.1)                                       # and still back on the plan by 2 s


def test_handback_cap_highway_gap_closes_in_time():
  _, end = handback_run(True, v=30.0, plan=0.0, wheel0=3.0, t_s=2.0)
  assert end == pytest.approx(0.0, abs=0.15)


def test_handback_cap_opens_when_a_curve_comes_up_and_stays_open():
  _, straight = handback_run(True, t_s=0.6)
  _, curve = handback_run(True, t_s=0.6, lat_after=1.0)                            # the plan curves 0.2 s after the release
  assert abs(curve - 1.8) > abs(straight - 1.8)                                    # opened: walks back faster
  _, back = handback_run(True, t_s=0.6, lat_after=0.0, lat=1.0)                    # opened at the release, curve then ends
  assert back == handback_run(False, t_s=0.6, lat_after=0.0, lat=1.0)[1]           # stays open


# --- low-speed turn-exit hold ---

def test_low_speed_hold_route_35_turn_exit():
  # route 00000035 seg 1, 21.9 s: 10 mph, wheel held at +8.4 deg, plan -15.5 deg after the turn; every release snapped
  h = C.LowSpeedReleaseHold()
  assert not h.update(True, True, 4.8, 8.4, -15.5, 0.1)                            # the press itself
  held = [h.update(False, True, 4.8, 8.4, -15.5, 0.1) for _ in range(150)]
  assert sum(held) == round(C.LOW_SPEED_HOLD_S / DT_CTRL) and not any(held[sum(held):])   # bounded, then released for good


@pytest.mark.parametrize("v,gap,lat", [(7.0, 24.0, 0.1), (4.8, 8.0, 0.1), (4.8, 24.0, 1.2)])
def test_low_speed_hold_off(v, gap, lat):
  # above 13 mph, plan and wheel agreeing, or a measured curve: the release is not held
  h = C.LowSpeedReleaseHold()
  h.update(True, True, v, gap, 0.0, lat)
  assert not h.update(False, True, v, gap, 0.0, lat)


def test_low_speed_hold_ends_when_plan_and_wheel_agree():
  h = C.LowSpeedReleaseHold()
  h.update(True, True, 4.8, 8.4, -15.5, 0.1)
  assert h.update(False, True, 4.8, 8.4, -15.5, 0.1)
  assert not h.update(False, True, 4.8, 8.4, 0.0, 0.1)                             # gap under 10 deg: released
  assert not h.update(False, True, 4.8, 8.4, -15.5, 0.1)                           # and not re-held without a new press


def test_low_speed_hold_needs_steering():
  h = C.LowSpeedReleaseHold()
  h.update(True, True, 4.8, 8.4, -15.5, 0.1)
  assert not h.update(False, False, 4.8, 8.4, -15.5, 0.1)


# --- low-speed let-go mid-turn (11-29) ---

def plan_turn(plans, wheel):
  """PlanTurnTracker after a 100 Hz plan sequence with the wheel held."""
  t = C.PlanTurnTracker()
  for p in plans:
    t.update(p, wheel)
  return t.holding_turn


def ramp(start, rate, s=0.4):
  return [start + rate * i * DT_CTRL for i in range(round(s / DT_CTRL))]


def test_plan_turn_tracker():
  assert plan_turn([90.0] * 40, 50.0)                        # mid-turn: the plan keeps the turn, the wheel has less
  assert plan_turn(ramp(214.0, 21.0), 180.7)                 # route 35 seg 30, 4.6 s: plan tightening, re-grabbed 0.6 s later
  assert not plan_turn(ramp(110.0, -60.0), 50.0)             # turn exit: the plan unwinds too
  assert not plan_turn(ramp(-48.0, 75.0), -35.9)             # route 35 seg 29, 46.0 s: plan unwinding behind the wheel
  assert not plan_turn([-15.5] * 40, 8.4)                    # route 35 seg 1: plan on the other side
  assert not plan_turn([-127.8] * 40, -158.7)                # route 35 seg 28: wheel past the plan (self-centering is toward it)
  assert not plan_turn([1.4] * 40, 0.5)                      # straight: the angle offset is not a turn
  t = C.PlanTurnTracker()
  t.update(90.0, 50.0)
  assert t.holding_turn and not t.reset() and not t.holding_turn


def test_unwind_catch_active():
  assert C.unwind_catch_active(True, 3.0, False)             # curves
  assert C.unwind_catch_active(False, C.LOW_SPEED_HOLD_MAX_V, False)    # 13 mph and up
  assert C.unwind_catch_active(False, 4.0, True)             # let go mid-turn below 13 mph
  assert not C.unwind_catch_active(False, 4.0, False)        # low-speed turn exit: LowSpeedReleaseHold's job


def test_low_speed_hold_not_while_plan_holds_turn():
  h = C.LowSpeedReleaseHold()
  h.update(True, True, 5.0, 50.0, 90.0, 0.5)
  assert not h.update(False, True, 5.0, 50.0, 90.0, 0.5, plan_holding_turn=True)
  assert not h.update(False, True, 5.0, 50.0, 90.0, 0.5)     # released for good until the next press


def low_speed_let_go(v, wheel0, plan0, plan_rate, caster_s=1.5, catch=True):
  """carstate's v3 release (Safe B + unwind catch, as gated in carstate.py) and the controller's low-speed hold, driver
  hands off at t=0 with the wheel self-centering (rate wheel/caster_s). Returns (s without steering, deg lost)."""
  h = safe_b()
  thr = M.angle_mode_threshold(2000.0, wheel0)
  h.update(2500.0, thr)
  tracker, hold = C.PlanTurnTracker(), C.LowSpeedReleaseHold()
  hold.update(True, True, v, wheel0, plan0, 0.0)
  for _ in range(30):                                        # plan history before the let-go
    tracker.update(plan0 - plan_rate * 0.3 + plan_rate * _ * DT_CTRL, wheel0)
  wheel, plan, t, holding = wheel0, plan0, 0.0, False
  while t < 3.0:
    rate = -wheel / caster_s
    lat = v * v * abs(np.tan(np.radians(wheel / 16.56))) / 2.66
    in_curve = lat >= M.ANGLE_V3_CURVE_LAT_ACCEL
    unwinding = (C.unwind_catch_active(in_curve, v, holding) if catch else in_curve or v >= C.LOW_SPEED_HOLD_MAX_V) and \
      M.angle_v3_unwinding(wheel, rate)
    pressed = h.update(40.0, M.angle_mode_threshold(2000.0, wheel), rate_allowed=abs(rate) < M.ANGLE_V3_RELEASE_CITY_MAX_RACK_RATE_DEG_S,
                       unwinding=unwinding, release_hold_s=M.ANGLE_V3_CURVE_RELEASE_HOLD_S if in_curve else None)
    holding = tracker.update(plan, wheel)                    # the controller, after carstate (read next frame)
    yielding = hold.update(pressed, True, v, wheel, plan, lat, plan_holding_turn=holding if catch else False) or pressed
    if not yielding:
      break
    wheel += rate * DT_CTRL
    plan += plan_rate * DT_CTRL
    t += DT_CTRL
  return t, abs(wheel0 - wheel)


@pytest.mark.parametrize("v,wheel,plan", [(5.0, 90.0, 90.0), (5.5, 60.0, 60.0), (4.0, 40.0, 45.0), (5.0, -90.0, -95.0)])
def test_let_go_mid_turn_at_low_speed_hands_back_quickly(v, wheel, plan):
  # 5bc71dd9 left the catch off under 13 mph and the turn-exit hold stacked on it: 1.59 s with no steering, 59 deg lost
  before_t, before_lost = low_speed_let_go(v, wheel, plan, 0.0, catch=False)
  t, lost = low_speed_let_go(v, wheel, plan, 0.0)
  assert before_t > 1.0
  assert t <= M.ANGLE_V3_UNWIND_LOW_TORQUE_S + 2 * DT_CTRL and lost < 0.4 * before_lost


def test_low_speed_turn_exit_keeps_its_hold():
  # the plan unwinding behind the wheel at a turn exit (route 35 seg 29, 46.0 s: wheel -36, plan -22 at +75 deg/s): no
  # catch, and the turn-exit hold still runs once the press ends
  t_exit, _ = low_speed_let_go(5.1, -35.9, -48.0, 75.0)
  t_mid, _ = low_speed_let_go(5.1, -35.9, -48.0, 0.0)
  assert t_exit > M.ANGLE_V3_RELEASE_HOLD_S and t_mid <= M.ANGLE_V3_UNWIND_LOW_TORQUE_S + 2 * DT_CTRL


# --- resume after a yield ---

def resume_overshoot(rate, v=10.0, angle=30.0, plan=30.0):
  s = C.AngleModeSender()
  s.linear = True
  s.update(True, plan, angle, v, True, 0.0, 1.25)
  for _ in range(5):
    C.sender_follow(s, angle, rate, v)
  lo, hi = s.apply_angle, s.apply_angle
  for _ in range(100):
    s.update(True, plan, angle, v, True, rate, 1.25)
    lo, hi = min(lo, s.apply_angle), max(hi, s.apply_angle)
  return angle - lo, hi - angle


def test_resume_does_not_carry_an_unwind_away_from_the_plan():
  away, _ = resume_overshoot(-20.0)     # self-centering out of a 30 deg city curve
  assert away < 0.05                    # was 2.2 deg further from the plan


def test_resume_toward_the_plan_keeps_the_wheel_rate():
  s = C.AngleModeSender()
  s.linear = True
  s.update(True, 20.0, 10.0, 10.0, True, 0.0, 1.25)
  for _ in range(5):
    C.sender_follow(s, 10.0, 15.0, 10.0)
  s.update(True, 20.0, 10.0, 10.0, True, 15.0, 1.25)
  assert s.apply_rate > 0.0             # moving toward the plan: not stopped


def test_cold_engage_keeps_the_wheel_rate():
  # the zeroing is only for the first frame after a YIELD; a cold engage still eases a turning wheel down
  s = C.AngleModeSender()
  s.linear = True
  s.update(False, 0.0, 30.0, 10.0, True, 20.0, 1.25)     # idle: the trajectory seeds from the wheel and its rate
  s.update(True, 0.0, 30.0, 10.0, True, 20.0, 1.25)
  assert s.apply_rate > 0.0                                # turning away from the plan, eased down rather than stopped


# --- curves never lose effort to comfort shaping (owner, 11-28) ---

@pytest.mark.parametrize("lat", [1.0, 1.5, 3.0])
def test_pre_yield_never_acts_in_a_highway_curve(lat):
  # highway curves sit at small wheel angles: 4 deg = 0.9 m/s^2 at 35 m/s
  for f in (0.6, 0.8, 1.0, 1.5):
    assert C.pre_yield_effort(f * THR, THR, 4.0, lat) == 1.0


def test_handback_fade_shape():
  assert C.handback_fade_s(1.25, 0.0) == pytest.approx(1.25)
  assert C.handback_fade_s(1.25, 2.0) == pytest.approx(C.CURVE_FADE_UP_S)                # curve: short ramp
  assert C.handback_fade_s(0.3, 2.0) == pytest.approx(0.3)                               # never longer than the setting
  assert C.handback_fade_s(0.0, 0.0) == 0.0 and C.handback_fade_s(0.0, 3.0) == 0.0       # setting off stays off
  assert C.handback_fade_s(1.25, float("inf")) == pytest.approx(C.CURVE_FADE_UP_S)       # no curvature, turned plan


def test_handback_ramp_never_longer_as_the_curve_tightens():
  ramps = [C.handback_fade_s(1.25, lat) for lat in np.linspace(0.0, 3.0, 61)]
  assert all(b <= a + 1e-12 for a, b in zip(ramps, ramps[1:], strict=False))
  assert all(r <= 1.25 + 1e-12 for r, lat in zip(ramps, np.linspace(0.0, 3.0, 61), strict=True) if lat >= 1.5)


def test_curve_release_hold_is_short():
  h = safe_b()
  h.update(2500.0, THR)
  frames = 0
  while h.update(40.0, THR, release_hold_s=M.ANGLE_V3_CURVE_RELEASE_HOLD_S) and frames < 100:
    frames += 1
  assert (frames + 1) * DT_CTRL == pytest.approx(M.ANGLE_V3_CURVE_RELEASE_HOLD_S, abs=0.011)
  h = M.SteeringPressedHysteresis(0.1)
  h.update(2500.0, THR)
  states = [h.update(40.0, THR, release_hold_s=1.0) for _ in range(12)]
  assert states.index(False) == 9                       # an override can only shorten the hold, never lengthen it


def curve_release_loss(fade_s, hold=False, v=10.0, curve=30.0, wheel0=26.0, align=1.5, stiff=25.0, t_s=1.5):
  """Driver lets go 4 deg short of a 30 deg city curve; the wheel self-aligns toward center (align /s) and the angle loop
  pulls it toward the sent angle (stiff /s). Returns the most it unwinds below where it was let go."""
  s = C.AngleModeSender()
  s.linear = True
  s.update(True, curve, curve, v, True, 0.0, 1.25)
  for _ in range(10):
    C.sender_follow(s, wheel0, 0.0, v)
  wheel, low = wheel0, wheel0
  for _ in range(int(t_s / DT_CTRL)):
    s.update(True, curve, wheel, v, True, 0.0, fade_s, effort_fade=not hold)
    wheel += DT_CTRL * (stiff * (s.out_angle - wheel) - align * wheel)
    low = min(low, wheel)
  return wheel0 - low, wheel


def test_curve_handback_holds_the_curve():
  lat = 2.4                                             # m/s^2 planned: a city curve
  before, _ = curve_release_loss(1.25)                  # the setting's ramp, as the branch had it: 6.6 deg unwound
  assert C.curve_hold(lat) and C.handback_fade_s(1.25, lat) == pytest.approx(C.CURVE_FADE_UP_S)
  after, end = curve_release_loss(C.handback_fade_s(1.25, lat), hold=True)
  assert after < 0.25 * before                          # 1.2 deg
  assert end > 26.0                                     # and it ends past where it was let go, toward the curve


def test_curve_hold_threshold():
  assert not C.curve_hold(1.9) and C.curve_hold(2.0) and C.curve_hold(float("inf"))


@pytest.mark.parametrize("v,angle0,unwind", [(8.0, 90.0, 60.0), (10.0, 30.0, 30.0), (30.0, 6.0, 12.0), (30.0, 6.0, 0.0)])
def test_worst_case_without_steering_after_letting_go_in_a_curve(v, angle0, unwind):
  # in a curve (measured lateral accel over ANGLE_V3_CURVE_LAT_ACCEL) openpilot is back within the curve hold, whether
  # the wheel self-centers fast (rate gate blocked), slowly, or not at all
  h = safe_b()
  h.update(2500.0, THR)
  angle, t = angle0, 0.0
  while h.pressed and t < 3.0:
    rate = -np.sign(angle) * unwind if abs(angle) > 0.5 else 0.0
    h.update(40.0, THR, rate_allowed=abs(rate) < rate_gate(v, angle), unwinding=M.angle_v3_unwinding(angle, rate),
             release_hold_s=M.ANGLE_V3_CURVE_RELEASE_HOLD_S)
    angle += rate * DT_CTRL
    t += DT_CTRL
  assert t <= M.ANGLE_V3_CURVE_RELEASE_HOLD_S + DT_CTRL     # was up to 0.74 s


def test_highway_exit_loop():
  # a 60 m cloverleaf loop at 30 mph (13.4 m/s): 3.0 m/s^2, ~47 deg of wheel -- openpilot's planning limit; faster needs
  # the driver (stock ACC does not slow for it). None of the override smoothing may take effort away in here.
  v, wheel, lat = 13.4, 47.0, 3.0
  thr = M.angle_mode_threshold(2000.0, wheel)
  assert thr == 2000.0                                              # full press threshold from 45 deg
  assert 1601.0 < thr                                               # hands-off column torque at 45-90 deg peaked 1601
  for f in (0.6, 0.8, 0.99):
    assert C.pre_yield_effort(f * thr, thr, wheel, lat) == 1.0      # no pre-yield ease
  assert C.curve_hold(lat)                                          # handback at full effort at once
  assert C.handback_fade_s(1.25, lat) == pytest.approx(C.CURVE_FADE_UP_S)
  assert C.handback_rate_cap(v, 0.0, lat, 10.0, True) == 0.0        # no straight-road return cap
  h = C.LowSpeedReleaseHold()                                       # 30 mph: no low-speed hold
  h.update(True, True, v, wheel, 0.0, lat)
  assert not h.update(False, True, v, wheel, 0.0, lat)
  # let go mid-loop: back within the curve hold whether the wheel stays or self-centers fast
  for unwind in (0.0, 40.0):
    h = safe_b()
    h.update(2500.0, thr)
    angle, t = wheel, 0.0
    while h.pressed and t < 3.0:
      rate = -unwind
      h.update(40.0, thr, rate_allowed=abs(rate) < rate_gate(v, angle), unwinding=M.angle_v3_unwinding(angle, rate),
               release_hold_s=M.ANGLE_V3_CURVE_RELEASE_HOLD_S)
      angle += rate * DT_CTRL
      t += DT_CTRL
    assert t <= M.ANGLE_V3_CURVE_RELEASE_HOLD_S + DT_CTRL
  # the city-straight accel damping only acts under 10 deg: a loop entry tracks at full accel
  damped, plain = C.AngleModeSender(), C.AngleModeSender()
  for s in (damped, plain):
    s.linear = True
  scale = C.CITY_STRAIGHT_ACCEL_SCALE
  try:
    for i in range(150):
      target = min(wheel, 40.0 * i * DT_CTRL)
      damped.update(True, target, damped.apply_angle, v, True, 0.0, 0.0)
      C.CITY_STRAIGHT_ACCEL_SCALE = [1.0, 1.0]
      plain.update(True, target, plain.apply_angle, v, True, 0.0, 0.0)
      C.CITY_STRAIGHT_ACCEL_SCALE = scale
  finally:
    C.CITY_STRAIGHT_ACCEL_SCALE = scale
  assert abs(damped.apply_angle - plain.apply_angle) < 0.2
