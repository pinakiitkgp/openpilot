from unittest.mock import patch

import pytest

from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.starpilot.longitudinal.cruise_ceiling import CruiseCeiling, driver_cruise_target_mps
from openpilot.starpilot.longitudinal.tests.test_cruise_ceiling import ACTIVE
from openpilot.starpilot.longitudinal.tests.test_encouragement import frame
from openpilot.starpilot.longitudinal.upstream import planner as stock_planner


def crv():
  cp = CarInterface.get_non_essential_params(CAR.HONDA_CRV_5G)
  cp.openpilotLongitudinalControl = True
  cp.pcmCruise = False
  return cp


def test_crv_calibration_respects_city_speed_and_cruise_ownership():
  cp = crv()
  for mph, correction in ((30., 0.), (45., 0.), (52.5, .0135), (60., .027), (73., .027)):
    assert driver_cruise_target_mps(cp, mph * CV.MPH_TO_KPH) == pytest.approx(mph * CV.MPH_TO_MS * (1. - correction))
  assert driver_cruise_target_mps(cp, V_CRUISE_UNSET) == V_CRUISE_MAX * CV.KPH_TO_MS
  assert driver_cruise_target_mps(cp, V_CRUISE_MAX + 10.) == pytest.approx(V_CRUISE_MAX * CV.KPH_TO_MS * .973)

  for openpilot_long, pcm_cruise in ((False, False), (True, True)):
    cp.openpilotLongitudinalControl, cp.pcmCruise = openpilot_long, pcm_cruise
    assert driver_cruise_target_mps(cp, 73. * CV.MPH_TO_KPH) == pytest.approx(73. * CV.MPH_TO_MS)
  civic = CarInterface.get_non_essential_params(CAR.HONDA_CIVIC)
  assert driver_cruise_target_mps(civic, 73. * CV.MPH_TO_KPH) == pytest.approx(73. * CV.MPH_TO_MS)


@pytest.mark.parametrize("planner_module", (stock_planner, longitudinal_planner))
@pytest.mark.parametrize("experimental", (False, True))
def test_crv_planner_uses_corrected_target_and_respects_lower_speed_limit(planner_module, experimental):
  cp = crv()
  sm, _ = frame(0)
  set_kph = 73. * CV.MPH_TO_KPH
  sm['carState'].vEgo = 73. * CV.MPH_TO_MS
  sm['carState'].vCruise = sm['carState'].vCruiseCluster = set_kph
  sm['selfdriveState'].experimentalMode = experimental
  sm['selfdriveState'].enabled = True
  planner = planner_module.LongitudinalPlanner(cp, init_v=sm['carState'].vEgo)
  corrected = 73. * CV.MPH_TO_MS * .973
  lower_cap = 70. * CV.MPH_TO_MS
  with patch.object(planner_module, 'get_cruise_accel', wraps=planner_module.get_cruise_accel) as cruise:
    for ceiling, expected in ((None, corrected), (CruiseCeiling(lower_cap, ACTIVE), lower_cap)):
      planner.update(sm, cruise_ceiling=ceiling)
      assert cruise.call_args.args[1] == pytest.approx(expected)
    assert planner.output_a_target < 0.
  assert sm['carState'].vCruise == pytest.approx(set_kph)
  assert sm['carState'].vCruiseCluster == pytest.approx(set_kph)
