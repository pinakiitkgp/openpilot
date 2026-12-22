import math
from typing import Any
from types import SimpleNamespace

from openpilot.starpilot.longitudinal.upstream import force_stop_port as port

DT = 0.05


def plan(**kw):
  base = {'model_ns': 100, 'speed_ceiling_mps': 10.0, 'obstacle_m': 40.0, 'forcing': True, 'should_stop': False,
              'tracked_distance_m': 83.0, 'resume_override': False}
  base.update(kw)
  return SimpleNamespace(**base)


def test_force_stop_setting_switches_the_port(monkeypatch):
  from openpilot.starpilot import feature_runtime
  cp = SimpleNamespace(openpilotLongitudinalControl=True, carFingerprint='HONDA_ACCORD')
  setting = {'on': False}
  monkeypatch.setattr(feature_runtime, 'requested', lambda params, feature, **kw: feature == 'vision_stop' and setting['on'])
  monkeypatch.setattr(port, 'ForceStopPort', lambda params, cp: 'port')
  assert port.create(object(), cp) is None            # Force Stop off: stock OP planner
  setting['on'] = True
  assert port.create(object(), cp) == 'port'          # Force Stop on
  assert port.create(None, cp) is None                # no params: off
  assert port.create(object(), cp, icbm_planner=True) == 'port'   # ICBM (planned as op-long) gets the port too
  assert port.create(None, cp, icbm_planner=True) is None
  cp.openpilotLongitudinalControl = False
  assert port.create(object(), cp) is None

def accel(*args) -> float:
  """stop_accel for inputs that must give a number (None only for unusable inputs, tested separately)."""
  value = port.stop_accel(*args)
  assert value is not None
  return value


def test_on_the_profile_asks_the_profile_decel():
  decel, room = 0.65, 77.0
  ceiling = math.sqrt(2 * decel * room)
  assert math.isclose(accel(ceiling, ceiling, room, -0.65, DT), -decel, rel_tol=1e-9)


def test_under_the_profile_asks_nothing_and_fades_in():
  assert accel(8.0, 10.0, 77.0, 0.3, DT) == 0
  half = accel(9.5, 10.0, 77.0, -2.0, DT)
  full = accel(10.0, 10.0, 77.0, -2.0, DT)
  assert full < half < 0


def test_above_the_profile_asks_more_but_never_below_the_floor():
  on = accel(10.0, 10.0, 77.0, -3.0, DT)
  above = accel(12.0, 10.0, 77.0, -3.0, DT)
  assert above < on
  assert accel(20.0, 2.0, 1.0, -3.0, DT) == port.MIN_ACCEL
  assert math.isclose(accel(1.0, 0.6, 0.2, -3.0, DT), -0.5)  # last meters: eases off, no grab
  assert accel(20.0, 2.0, -5.0, -3.0, DT) == port.MIN_ACCEL


def test_onset_is_jerk_limited_from_zero_even_while_accelerating():
  first = accel(15.0, 14.5, 50.0, 0.8, DT)
  assert math.isclose(first, -port.ONSET_JERK * DT)
  second = accel(15.0, 14.5, 50.0, first, DT)
  assert math.isclose(second, -2 * port.ONSET_JERK * DT)


def test_bad_inputs_give_no_candidate():
  assert port.stop_accel(float('nan'), 10.0, 50.0, 0.0, DT) is None
  assert port.stop_accel(-1.0, 10.0, 50.0, 0.0, DT) is None
  assert port.stop_accel(5.0, 10.0, float('inf'), 0.0, DT) is None
  assert port.candidate(None, 50.0, speed=5.0, prev_accel=0.0, dt=DT) is None
  assert port.candidate(plan(forcing=False), 50.0, speed=5.0, prev_accel=0.0, dt=DT) is None
  assert port.candidate(plan(speed_ceiling_mps=None), 50.0, speed=5.0, prev_accel=0.0, dt=DT) is None
  assert port.candidate(plan(), None, speed=5.0, prev_accel=0.0, dt=DT) is None


def test_plan_rejects_match_the_starpilot_planner():
  ok: dict[str, Any] = {'model_ns': 100, 'reset_state': False, 'gas': False, 'brake': False, 'force_decel': False}
  p = plan()
  assert port.accepted(p, **ok) is p
  assert port.accepted(None, **ok) is None
  for key, value in (('model_ns', 101), ('reset_state', True), ('gas', True), ('brake', True), ('force_decel', True)):
    changed: dict[str, Any] = {**ok, key: value}
    assert port.accepted(p, **changed) is None


def test_held_stop_asks_zero_and_stops_through_should_stop():
  held = plan(speed_ceiling_mps=0.0, should_stop=True, tracked_distance_m=0.0)
  assert port.candidate(held, -6.0, speed=0.0, prev_accel=-0.5, dt=DT) == 0


def test_resume_floor_only_after_resume_at_low_speed_without_lead():
  ok: dict[str, Any] = {'speed': 0.0, 'v_cruise': 20.0, 'reset_state': False, 'fcw': False, 'allow_throttle': True, 'lead_present': False, 'solver_ok': True}
  resumed = plan(forcing=False, resume_override=True)
  assert port.resume_floor(resumed, -0.4, **ok) == port.RESUME_ACCEL
  assert port.resume_floor(resumed, 0.6, **ok) == 0.6
  assert port.resume_floor(plan(forcing=False), -0.4, **ok) == -0.4
  assert port.resume_floor(plan(resume_override=True), -0.4, **ok) == -0.4
  for key, value in (('speed', 3.0), ('lead_present', True), ('fcw', True), ('allow_throttle', False), ('solver_ok', False)):
    changed: dict[str, Any] = {**ok, key: value}
    assert port.resume_floor(resumed, -0.4, **changed) == -0.4


def test_closed_loop_reaches_the_handoff_point_slowly():
  # a car with 0.3 s delay and 0.35 s lag riding the 0.65 profile from 15 m/s arrives near the profile's end speed
  for decel, room0, v0 in ((0.65, 180.0, 15.0), (1.4, 80.0, 15.0), (0.65, 40.0, 9.0)):
    x, v, a, cmd, queue = 0.0, v0, 0.0, 0.0, [0.0] * 6
    peak = 0.0
    while v > 0.6 and x < room0 + 5:
      room = room0 - x
      cmd = accel(v, math.sqrt(2 * decel * max(room, 0.0)), room, cmd, DT)
      queue.append(cmd)
      a += (queue.pop(0) - a) * DT / 0.35
      v = max(0.0, v + a * DT)
      x += v * DT
      peak = min(peak, cmd)
    assert room0 - 3.0 < x < room0 + 3.0, (decel, x)
    needed = max(decel, v0 ** 2 / (2 * room0))  # the third case enters above the profile
    assert peak > -max(1.25 * needed, needed + 0.45), (decel, peak)  # a late start costs some extra braking
