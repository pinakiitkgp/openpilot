"""Opt-in CR-V stop and go, using scripted inputs in both longitudinal planners."""
from unittest.mock import patch

import numpy as np
import pytest

from openpilot.starpilot.longitudinal.set_speed_assist import stop_go
from openpilot.starpilot.longitudinal.set_speed_assist.controller import SetSpeedAssistController
from openpilot.starpilot.longitudinal.set_speed_assist.tests.helpers import FakeParams, T_IDXS
from openpilot.starpilot.longitudinal.set_speed_assist.tests.test_crv_rolling import step
from openpilot.starpilot.longitudinal.set_speed_assist.tests.test_planner_hook import CARS, PLANNERS, PlannerRun, car_params, route


def controller(on=True, ssa=True):
  return SetSpeedAssistController(params=FakeParams(SetSpeedAssist=ssa, CrvPersonalizedStopGo=on))


def test_manual_pace_limits_only_added_acceleration():
  for speed in np.linspace(.3, 8., 160):
    for following in (False, True):
      for model in (-1., 0., .25, 1.9):
        for lift in (0., .1, 1., 2.):
          value, jerk = stop_go.limit(speed, following, model, model + lift, 1.25, 8.)
          assert model <= value <= model + lift
          assert 0. < jerk <= 1.25
  assert stop_go.limit(.3, True, .25, 1.8, 1.25, 8.) == (1.8, 1.25)
  assert stop_go.limit(8., True, .25, 1.8, 1.25, 8.) == (1.8, 1.25)
  pace, jerk = stop_go.limit(1., True, .25, 1.8, 1.25, 8.)
  assert 1.2 < pace < 1.4
  assert jerk == pytest.approx(1.25 * 2.7 / 4.1)
  assert stop_go.limit(1., False, .25, 1.8, 1.25, 8.) == (1.8, 1.25)


@pytest.mark.parametrize("args", [
  {"speed": 0.}, {"speed": .2}, {"speed": 8.}, {"speed": 20.}, {"lead_gate": False},
  {"follow_seconds": None}, {"follow_seconds": float("nan")}, {"follow_seconds": 1.8},
  {"is_e2e": False}, {"reset_state": True}, {"a_model": -.8}, {"a_model": 1.9},
])
def test_unmodified_paths(args):
  off, on = controller(False), controller()
  for tick in range(42):
    assert step(on, tick, **args) == step(off, tick, **args)
    assert on.rise_jerk == off.rise_jerk


@pytest.mark.parametrize("args", [
  {"should_stop": True}, {"curve_active": True}, {"edit": lambda sm: sm.logMonoTime.update(radarState=1)},
  {"edit": lambda sm: setattr(sm["carState"], "brakePressed", True)},
  {"edit": lambda sm: setattr(sm["carState"], "gasPressed", True)},
  {"edit": lambda sm: setattr(sm["carState"], "leftBlinker", True)},
  {"edit": lambda sm: setattr(sm["controlsState"], "forceDecel", True)},
  {"edit": lambda sm: setattr(sm["modelV2"].action, "shouldStop", True)},
])
def test_interruption_clears_assist(args):
  assist = controller()
  for tick in range(45):
    step(assist, tick)
  assert assist.lift > 0.
  assert step(assist, 45, **args) == .25
  assert assist.lift == assist.rolling_pace == 0.


def test_falling_limits_and_recovery_with_profile():
  assist = controller()
  for tick in range(50):
    step(assist, tick)
  assert 1.2 < assist.candidate < 1.4
  assert step(assist, 50, a_cruise=.55) == pytest.approx(.55)
  assert step(assist, 51, a_mpc=.35) == pytest.approx(.35)
  assert step(assist, 52) <= .35 + assist.dt * assist.rise_jerk
  assert step(assist, 53, a_model=-1., should_stop=True) == -1.


def test_switch_polling_and_older_params():
  on, off = controller(ssa=False), controller(False, False)
  assert step(on, 0) == step(off, 0)
  assert not on.personalized_stop_go
  on.params.values["SetSpeedAssist"] = True
  for tick in range(1, on.params_frames + 1):
    step(on, tick)
  assert on.personalized_stop_go
  on.params.values["CrvPersonalizedStopGo"] = False
  for tick in range(on.params_frames + 1, 2 * on.params_frames + 1):
    step(on, tick)
  assert on.enabled and not on.personalized_stop_go

  class OldParams:
    def get_bool(self, key):
      if key == stop_go.KEY:
        raise RuntimeError("unknown parameter")
      return True

  older = SetSpeedAssistController(params=OldParams())
  assert step(older, 0) == step(controller(False), 0)
  assert older.enabled and not older.personalized_stop_go


@pytest.mark.parametrize("kind", PLANNERS)
@pytest.mark.parametrize("car", ["crv", "civic"])
def test_profile_in_real_planner(kind, car):
  cp = car_params(*CARS[car])
  cp.radarUnavailable = False
  module = PLANNERS[kind]

  def run_trace(enabled):
    with patch.object(module, "set_speed_assist_candidate", route(kind)), PlannerRun(module, cp, True, kind=kind, init_v=4.) as run:
      run.params.values[stop_go.KEY] = enabled
      outputs = []
      for tick in range(60):
        out = run.step(tick, v_ego=4., lead=(35., 5.), a_desired=.25, plan_v=(4. + np.minimum(.5 * T_IDXS, 2.)).tolist())
        assert out["owned"] and out["published"] == 0.
        assert out["output"] <= min(out["args"]["a_mpc"], out["args"]["a_cruise"]) + 1e-6
        outputs.append(out["output"])
      stop = run.step(60, v_ego=4., lead=(10., -4.), a_desired=-1., model_should_stop=True)
      assert stop["output"] <= 0. and run.planner.output_should_stop
      return np.array(outputs)

  ordinary, personalized = run_trace(False), run_trace(True)
  if car == "crv":
    assert np.max(ordinary - personalized) > .1
    assert np.all(personalized <= ordinary + 1e-6)
  else:
    np.testing.assert_array_equal(personalized, ordinary)


def test_losing_a_lead_does_not_release_stored_lift():
  assist = controller()
  for tick in range(45):
    step(assist, tick, speed=4.)
  previous = assist.candidate
  assert assist.lift <= previous - assist.model + 1e-6
  assert assist.rolling_pace == 0.
  clear = step(assist, 45, speed=4., lead=None)
  assert previous < clear <= previous + assist.rise_jerk * assist.dt
  assert step(assist, 46, speed=4., lead=None, edit=lambda sm: setattr(sm['radarState'].leadTwo, 'present', True)) <= previous + 1e-6
