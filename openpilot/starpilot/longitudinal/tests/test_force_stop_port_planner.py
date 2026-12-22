"""The Force Stop port inside the OP planner. Needs the compiled MPC, so it runs on the device or Linux only."""
import pytest

from openpilot.starpilot.longitudinal.enhanced_stop import StopPlan
from openpilot.starpilot.longitudinal.set_speed_assist.tests.test_planner_hook import CARS, V_EGO, car_params, make_frame
from openpilot.starpilot.longitudinal.upstream import force_stop_port as port
from openpilot.starpilot.longitudinal.upstream.mpc import LongitudinalPlanSource
from openpilot.starpilot.longitudinal.upstream.planner import LongitudinalPlanner

DT = 0.05
ROOM = 80.0  # at V_EGO = 20 m/s the stop needs 2.5 m/s^2: the candidate's floor


def committed(sm, *, stale=False, should_stop=False, ceiling=V_EGO, room=ROOM):
  plan = StopPlan(model_ns=sm.logMonoTime['modelV2'] - (1 if stale else 0), speed_ceiling_mps=ceiling, obstacle_m=room,
                  forcing=True, should_stop=should_stop, tracked_distance_m=room + 6.0)
  return plan, room


def drive(plan_for=None, *, frames=100, edit=None):
  planner = LongitudinalPlanner(car_params(*CARS['civic']), init_v=V_EGO)
  out = []
  for tick in range(frames):
    sm, _ = make_frame(tick)
    if edit is not None:
      edit(sm)
    if plan_for is None:
      planner.update(sm)
    else:
      plan, room = plan_for(sm)
      planner.update(sm, stop_plan=plan, stop_room=room)
    out.append((float(planner.output_a_target), bool(planner.output_should_stop), planner.mpc.source))
  return out


def test_without_a_plan_the_planner_is_unchanged():
  assert drive(lambda sm: (None, None)) == drive()


def test_committed_stop_brakes_through_its_own_candidate():
  out = drive(committed)
  targets = [target for target, _, _ in out]
  assert targets[-1] <= -2.0
  assert targets[-1] >= port.MIN_ACCEL - 1e-6
  assert min(b - a for a, b in zip(targets, targets[1:], strict=False)) >= -port.ONSET_JERK * DT - 1e-6  # the onset is not a step
  assert out[-1][2] == LongitudinalPlanSource.cruise
  assert not out[-1][1]


def test_well_under_the_profile_nothing_changes():
  assert drive(lambda sm: committed(sm, ceiling=V_EGO + 5.0, room=400.0)) == drive()


def test_should_stop_follows_the_plan():
  out = drive(lambda sm: committed(sm, should_stop=True, ceiling=0.4, room=0.1), frames=20)
  assert out[-1][1]
  assert not drive(frames=20)[-1][1]


@pytest.mark.parametrize('field', ['brakePressed', 'gasPressed'])
def test_a_pedal_drops_the_plan(field):
  def press(sm):
    setattr(sm['carState'], field, True)
  assert drive(committed, edit=press) == drive(edit=press)


def test_a_plan_from_another_model_frame_is_ignored():
  assert drive(lambda sm: committed(sm, stale=True)) == drive()
