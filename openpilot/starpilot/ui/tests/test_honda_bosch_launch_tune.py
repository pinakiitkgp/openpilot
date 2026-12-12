"""Vehicle-section toggle for the Bosch-A Accord launch tune (HondaBoschLaunchTune)."""

import tempfile
import unittest
from dataclasses import replace

from openpilot.common.params import Params
from openpilot.starpilot.ui.feature_settings_owner import FeatureSettingsOwner
from openpilot.starpilot.ui.feature_settings_state import row_change


def honda_params(identity, alpha_long):
  from opendbc.car import gen_empty_fingerprint
  from opendbc.car.honda.interface import CarInterface
  return CarInterface.get_params(identity, gen_empty_fingerprint(), [], alpha_long, False, False)


class HondaBoschLaunchTuneTests(unittest.TestCase):
  def setUp(self):
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.params = Params(self.temp.name)
    self.fingerprint = "HONDA ACCORD"
    self.owner = FeatureSettingsOwner(self.params, lambda group: True, vehicle_fingerprint=lambda: self.fingerprint)

  def _vehicle_rows(self):
    return self.owner.snapshot('vehicle', parked=True, system_long=True, lateral_context=True, metric=False).rows

  def _row(self):
    return next(row for row in self._vehicle_rows() if row.key == "HondaBoschLaunchTune")

  def test_accord_bosch_a_with_longitudinal_shows_the_toggle(self):
    from opendbc.car.honda.values import CAR
    cp = honda_params(CAR.HONDA_ACCORD, True)
    self.assertTrue(cp.openpilotLongitudinalControl)
    self.fingerprint = cp.carFingerprint
    self.owner.vehicle_params = lambda: cp
    row = self._row()
    self.assertEqual(row.value, "Off")
    self.assertTrue(row.available)

  def test_civic_bosch_hides_the_toggle(self):
    from opendbc.car.honda.values import CAR
    cp = honda_params(CAR.HONDA_CIVIC_BOSCH, True)
    self.fingerprint = cp.carFingerprint
    self.owner.vehicle_params = lambda: cp
    self.assertNotIn("HondaBoschLaunchTune", [row.key for row in self._vehicle_rows()])

  def test_accord_without_longitudinal_hides_the_toggle(self):
    from opendbc.car.honda.values import CAR
    cp = honda_params(CAR.HONDA_ACCORD, False)
    self.assertFalse(cp.openpilotLongitudinalControl)
    self.fingerprint = cp.carFingerprint
    self.owner.vehicle_params = lambda: cp
    self.assertNotIn("HondaBoschLaunchTune", [row.key for row in self._vehicle_rows()])

  def test_without_car_params_hides_the_toggle(self):
    self.owner.vehicle_params = lambda: None
    self.assertNotIn("HondaBoschLaunchTune", [row.key for row in self._vehicle_rows()])

  def test_toggle_defaults_off_and_applies_the_saved_preference(self):
    from opendbc.car.honda.values import CAR
    self.assertIs(self.params.get_default_value("HondaBoschLaunchTune"), False)
    cp = honda_params(CAR.HONDA_ACCORD, True)
    self.fingerprint = cp.carFingerprint
    self.owner.vehicle_params = lambda: cp
    row = self._row()
    self.assertEqual(row.value, "Off")
    request = row_change(row)
    assert request is not None
    self.assertTrue(self.owner.apply(replace(request, confirmation=True)))
    self.assertTrue(self.params.get_bool("HondaBoschLaunchTune"))
    self.assertEqual(self._row().value, "On")


if __name__ == "__main__":
  unittest.main()
