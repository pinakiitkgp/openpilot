"""CR-V non-PCM cruise hooks from Zoompilot cruise_ext.py (79413326)."""

import numpy as np

from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_MAX
from openpilot.zoompilot.cruise_arbiter import CruiseArbiter


class ZoompilotCruiseHelper(VCruiseHelper):
  """Use the same 100 Hz session for button ownership and the planner's speed limit cap."""
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.cruise_arbiter = CruiseArbiter(CP, CP_SP)
    self.cruise_arbiter.read_params(self.params)

  def read_custom_set_speed_params(self):
    super().read_custom_set_speed_params()
    self.cruise_arbiter.read_params(self.params)

  def update_speed_limit_assist(self, is_metric, LP_SP):
    self.cruise_arbiter.is_metric = is_metric
    self.cruise_arbiter.update_limit(LP_SP)

  def update_enabled_state(self, CS, enabled):
    enabled = super().update_enabled_state(CS, enabled)
    speed = self.cruise_arbiter.step(CS, enabled, self.v_cruise_kph, self.v_cruise_cluster_kph)
    if self.cruise_arbiter.adopted_this_frame:
      self.v_cruise_kph = float(np.clip(round(speed, 1), self.v_cruise_min, V_CRUISE_MAX))
      self.v_cruise_cluster_kph = self.v_cruise_kph
    return enabled

  def update_speed_limit_assist_pre_active_confirmed(self, button_type):
    return self.cruise_arbiter.press_owned(button_type)

  def update_speed_limit_assist_v_cruise_non_pcm(self):
    # The arbiter already applied the session decision before the normal button increments.
    pass
