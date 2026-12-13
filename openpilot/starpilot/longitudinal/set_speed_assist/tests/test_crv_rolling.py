"""CR-V queue departures in Experimental mode. All inputs are scripted."""
from unittest.mock import patch

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.starpilot.longitudinal.set_speed_assist.controller import SetSpeedAssistController
from openpilot.starpilot.longitudinal.set_speed_assist.hook import e2e_candidate
from openpilot.starpilot.longitudinal.set_speed_assist.tests.helpers import FakeParams, T_IDXS
from openpilot.starpilot.longitudinal.set_speed_assist.tests.test_planner_hook import CARS, PlannerRun, car_params, make_frame, route, upstream_planner


def step(assist, tick, *, speed=4., lead=(18., 2.5), edit=None, plan=None, **overrides):
  if plan is None:
    plan = speed + np.minimum(.5 * T_IDXS, 2.)
  sm, now = make_frame(tick, v_ego=speed, lead=lead, plan_v=plan.tolist())
  if edit:
    edit(sm)
  args = {'a_model': .25, 'a_mpc': 2.0, 'a_cruise_prev': 1.8, 'a_cruise': 1.8, 'v_target': 30., 'is_e2e': True,
              'reset_state': False, 'should_stop': False, 'lead_gate': True, 'follow_seconds': 1.45}
  with patch('openpilot.starpilot.longitudinal.set_speed_assist.controller.monotonic_ns', return_value=now):
    return e2e_candidate(assist, AccelBoost(), sm, **(args | overrides))[0]


@pytest.fixture
def rolling():
  assist = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True))
  outputs = [step(assist, tick) for tick in range(60)]
  assert max(np.diff(outputs)) <= .070001
  assert outputs[-1] == pytest.approx(1.70)
  assert assist.rolling_pace == pytest.approx(.25)
  return assist


@pytest.mark.parametrize('options', [
  {'lead': None}, {'lead': (18., .5)}, {'lead': (12., 3.)}, {'speed': .6}, {'speed': 8.},
  {'follow_seconds': None}, {'follow_seconds': 1.8}, {'lead_gate': False}, {'a_model': 0.},
  {'is_e2e': False}, {'reset_state': True}, {'should_stop': True}, {'curve_offset': -.05},
  {'plan': np.full_like(T_IDXS, 4.)}, {'plan': 4. + np.minimum(.5 * T_IDXS, .5)},
  {'plan': 4. + np.minimum(.5 * T_IDXS, 2. - .35 * T_IDXS)}, {'plan': 5. + T_IDXS},
  {'edit': lambda sm: setattr(sm['radarState'].leadOne, 'radar', False)},
  {'edit': lambda sm: setattr(sm['radarState'].leadOne, 'modelProb', .7)},
  {'edit': lambda sm: setattr(sm['radarState'].leadOne, 'vLeadK', 4.)},
  {'edit': lambda sm: setattr(sm['radarState'].leadOne, 'aLeadK', -.1)},
  {'edit': lambda sm: setattr(sm['radarState'].leadOne, 'vRel', float('nan'))},
  {'edit': lambda sm: setattr(sm['radarState'].leadTwo, 'present', True)},
  {'edit': lambda sm: setattr(sm['modelV2'].meta, 'laneChangeState', log.LaneChangeState.laneChangeStarting)},
  {'edit': lambda sm: setattr(sm['modelV2'].orientationRate, 'z', [.25] * len(T_IDXS))},
  {'edit': lambda sm: setattr(sm['controlsState'], 'curvature', .06)},
  {'edit': lambda sm: setattr(sm['carState'], 'brakePressed', True)},
  {'edit': lambda sm: setattr(sm['carState'], 'gasPressed', True)},
  {'edit': lambda sm: setattr(sm['carState'], 'canTimeout', True)},
  {'edit': lambda sm: sm.logMonoTime.update(radarState=1)},
])
def test_increase_clears_on_first_disqualified_frame(rolling, options):
  # Compare with the same controller state and the ordinary approach ceiling.
  with patch('openpilot.starpilot.longitudinal.set_speed_assist.hook.rolling_allowance', return_value=0.):
    reference = SetSpeedAssistController(params=FakeParams(SetSpeedAssist=True))
    for tick in range(60):
      step(reference, tick)
    ordinary = step(reference, 60, **options)
  assert step(rolling, 60, **options) == pytest.approx(ordinary)
  assert rolling.rolling_pace == 0.
  assert step(rolling, 61) <= 1.450001


def test_repeated_or_discontinuous_model_time_cannot_build_pace(rolling):
  for tick in (59, 58, 88):
    assert step(rolling, tick) == pytest.approx(1.45)
  assert step(rolling, 89) == pytest.approx(1.48)


@pytest.mark.parametrize(('changes', 'expected'), [
  ({'a_mpc': 1.51}, 1.51), ({'a_cruise_prev': 1.48}, 1.48), ({'a_cruise': 1.44}, 1.44),
  ({'a_model': 1.9}, 1.9), ({'v_target': 8.}, np.sqrt(.52)), ({'v_target': 5.}, .30),
  ({'v_target': 4.}, .25), ({'a_model': -.6}, -.6),
  ({'lead': (14., 2.), 'follow_seconds': 1.25}, 1.70), ({'lead': (14., 2.), 'follow_seconds': 1.75}, 1.45),
])
def test_planner_and_distance_limits(rolling, changes, expected):
  assert step(rolling, 60, **changes) == pytest.approx(expected)


def test_stock_planner_pulling_away_then_stopping():
  cp = car_params(*CARS['crv'])
  cp.radarUnavailable = False
  with patch.object(upstream_planner, 'set_speed_assist_candidate', route('upstream')), \
       PlannerRun(upstream_planner, cp, True, kind='upstream', init_v=4.) as run:
    args = {'v_ego': 4., 'a_desired': .25, 'plan_v': (4. + np.minimum(.5 * T_IDXS, 2.)).tolist()}
    for tick in range(70):
      out = run.step(tick, lead=(35., 5.), **args)
      assert out['output'] <= min(out['args']['a_mpc'], out['args']['a_cruise']) + 1e-6
    assert out['output'] > 1.45
    stop = run.step(70, v_ego=4., lead=(10., -4.), a_desired=-1., model_should_stop=True)
    assert stop['output'] <= 0.
    assert run.planner.output_should_stop
    assert run.planner.set_speed_assist.rolling_pace == 0.
