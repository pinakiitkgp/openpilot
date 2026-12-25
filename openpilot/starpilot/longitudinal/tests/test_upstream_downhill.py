"""Exercise the stock planner with the shared Coast Downhills setting."""
import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.constants import CV
from openpilot.starpilot.longitudinal.cruise_ceiling import CruiseCeiling
from openpilot.starpilot.longitudinal.tests.test_cruise_ceiling import ACTIVE, snapshot
from openpilot.starpilot.longitudinal.tests.test_downhill_coast import Frame, LIMIT, NOW, SET_SPEED
from openpilot.starpilot.longitudinal.upstream.planner import LongitudinalPlanner


@pytest.mark.parametrize('case', ['clear', 'past-limit', 'lead', 'second-lead', 'stop', 'force', 'speed-limit',
                                  'flat', 'pedal', 'stale', 'below-set', 'invalid-can', 'throttle-blocked'])
def test_downhill_allowance_is_only_used_for_clear_descents(case):
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  frame = Frame(lead=case == 'lead', e2e=case == 'stop', force=case == 'force')
  ceiling = None
  if case == 'past-limit':
    frame['carState'].vEgo = LIMIT + 1.
  elif case == 'second-lead':
    frame['radarState'].leadTwo.present = True
  elif case == 'speed-limit':
    ceiling = CruiseCeiling(SET_SPEED - 1., ACTIVE)
  elif case == 'flat':
    frame['carControl'].orientationNED = [0., 0., 0.]
  elif case == 'pedal':
    frame['carState'].brakePressed = True
  elif case == 'stale':
    frame.alive['radarState'] = False
  elif case == 'below-set':
    frame['carState'].vEgo = SET_SPEED - 1.
  elif case == 'invalid-can':
    frame['carState'].canValid = False
  elif case == 'throttle-blocked':
    frame['modelV2'].meta.disengagePredictions.gasPressProbs = [0.] * 6
  speed = float(frame['carState'].vEgo)
  normal = LongitudinalPlanner(cp, init_v=speed, init_a=.4)
  coast = LongitudinalPlanner(cp, init_v=speed, init_a=.4)
  assert normal.downhill_surplus_mps == 0.
  coast.downhill_surplus_mps = 5 * CV.MPH_TO_MS
  for tick in range(30):
    now = NOW + tick * 50_000_000
    frame.logMonoTime.update(dict.fromkeys(frame, now - 20_000_000))
    normal.update(frame, cruise_ceiling=ceiling, now_ns=now)
    coast.update(frame, cruise_ceiling=ceiling, now_ns=now)
    if case in ('clear', 'past-limit'):
      assert coast.a_cruise <= 0. and coast.output_a_target <= 0.
    else:
      assert snapshot(coast) == snapshot(normal)
  if case == 'clear':
    assert normal.a_cruise < 0. and coast.a_cruise == 0.
  elif case == 'past-limit':
    assert coast.a_cruise < 0. and coast.output_a_target < 0.
