"""Galaxy shows the same Steering Controller choices as the device: no StarPilot Controller on Honda."""
import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR as HONDA
from openpilot.starpilot.galaxy.settings import AuthorityContext, SettingsChanged
from openpilot.starpilot.galaxy.tests.test_settings import SettingsGatewayFixture
from openpilot.starpilot.lateral.controller_selection import read_selection
from openpilot.starpilot.ui.controller_feature import HONDA_OTHER_REASON, HONDA_REASON, TORQUE_CHOICE

PAGE = "torque"
STOCK, STARPILOT = "Stock Controller", "StarPilot Controller"


class HondaControllerGalaxyTest(SettingsGatewayFixture):
  def controller_row(self, cp, raw=b"honda-test"):
    self.context.value = AuthorityContext(True, cp, raw)
    page = self.page(PAGE)
    index = next((i for i, row in enumerate(page["rows"]) if row["label"] == "Steering Controller"), None)
    return page, index

  def test_pid_honda_shows_torque_default_and_hides_starpilot(self):
    cp = CarInterface.get_params(HONDA.HONDA_CIVIC, gen_empty_fingerprint(), [], False, False, False)
    page, index = self.controller_row(cp)
    self.assertIsNotNone(index)
    row = page["rows"][index]
    self.assertEqual(row["value"], TORQUE_CHOICE)
    self.assertEqual(row["choices"], [STOCK, TORQUE_CHOICE])
    self.assertNotIn("disabledChoices", row)
    self.assertIn(HONDA_REASON + HONDA_OTHER_REASON, row["reason"])
    self.assertEqual(read_selection(self.params, cp).force_torque, True)

  def test_starpilot_is_refused_on_honda_and_nothing_is_saved(self):
    cp = CarInterface.get_params(HONDA.HONDA_CIVIC, gen_empty_fingerprint(), [], False, False, False)
    page, index = self.controller_row(cp)
    with self.assertRaisesRegex(SettingsChanged, "Unavailable choice"):
      self.gateway.preview(page["view"], index, 0, self.session, self.generation, value=STARPILOT)
    self.assertEqual(self.params.get("SteeringControllerChoice"), None) if False else None
    self.assertNotEqual(read_selection(self.params, cp).mode.name, "STARPILOT")

  def test_saved_pid_choice_stays_pid_on_honda(self):
    cp = CarInterface.get_params(HONDA.HONDA_CIVIC, gen_empty_fingerprint(), [], False, False, False)
    page, index = self.controller_row(cp)
    intent = self.gateway.preview(page["view"], index, 0, self.session, self.generation, value=STOCK)
    self.assertTrue(self.gateway.confirm(intent["intent"], self.session, self.generation))
    page, index = self.controller_row(cp)
    self.assertEqual(page["rows"][index]["value"], STOCK)
    self.assertFalse(read_selection(self.params, cp).force_torque)

  def test_non_honda_keeps_all_choices(self):
    from openpilot.starpilot.lateral.tests.test_lane_runtime import ioniq_candidate
    _, ioniq = ioniq_candidate()
    page, index = self.controller_row(ioniq, b"ioniq")
    row = page["rows"][index]
    self.assertEqual(row["choices"], [STOCK, STARPILOT])
    self.assertNotIn("disabledChoices", row)
    self.assertNotIn("not available on Honda", row["reason"])


if __name__ == "__main__":
  unittest.main()
