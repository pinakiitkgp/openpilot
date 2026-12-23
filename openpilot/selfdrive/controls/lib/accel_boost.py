import numpy as np
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.longitudinal.boost_preferences import BoostPreferences

PLAN_GATE = [-0.5, 1.0]  # m/s the plan runs ahead of holding the current speed: no boost at 0.5 behind, full boost at 1 ahead

# lead_slowing() and LEAD_GATE_* are kept for Set Speed Assist only (set_speed_assist/controller.py); AccelBoost does not use them.
# Lead gate (owner, 2026-11-12; replay only, not driven): no lift toward a lead that is closing or braking.
LEAD_GATE_HEADWAY_S = 3.0  # only leads within this time gap at v_ego (cut early slowdown while preserving radar_lift_limit)
LEAD_GATE_CLOSING_V = -0.5  # m/s, vRel below this is closing
LEAD_GATE_BRAKING_A = -0.5  # m/s^2, aLeadK below this is braking


def lead_slowing(sm, v_ego):
  try:
    radar_state = sm['radarState']
  except (KeyError, TypeError):
    return False
  for lead in (getattr(radar_state, 'leadOne', None), getattr(radar_state, 'leadTwo', None)):
    if lead is None or not lead.present:
      continue
    if float(lead.dRel) > LEAD_GATE_HEADWAY_S * max(v_ego, 0.0):
      continue
    if float(lead.vRel) < LEAD_GATE_CLOSING_V or float(lead.aLeadK) < LEAD_GATE_BRAKING_A:
      return True
  return False


def get_accel_boost(personality=log.LongitudinalPersonality.standard):
  # extra accel on top of the model's in m/s^2, and the extra fraction of the model's accel when speeding up
  if personality==log.LongitudinalPersonality.relaxed:
    return 0.0, 0.0
  elif personality==log.LongitudinalPersonality.standard:
    return 0.15, 0.1
  elif personality==log.LongitudinalPersonality.aggressive:
    return 0.3, 0.2
  else:
    raise NotImplementedError("Longitudinal personality not supported")


class AccelBoost:
  def __init__(self, dt=DT_MDL):
    self.preferences = None
    self.preference_frames = max(1, round(1.0 / dt))
    self.frames_until_read = 0
    self.enabled = False
    self.plan_ahead_filter = FirstOrderFilter(0.0, 0.3, dt, initialized=False)  # smooths 1-3 frame blips in the plan
    self.bias_filter = FirstOrderFilter(0.0, 1.0, dt)  # the bias drops at once when the plan slows and comes back over ~1 s

  def poll_enabled(self):
    if self.frames_until_read == 0:
      try:
        if self.preferences is None:
          self.preferences = BoostPreferences(Params())
        self.enabled = self.preferences.enabled()
      except (OSError, ValueError, RuntimeError):
        self.enabled = False
      if not self.enabled:
        self.reset()
      self.frames_until_read = self.preference_frames
    self.frames_until_read -= 1
    return self.enabled

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.bias_filter.x = 0.0

  def update(self, sm, output_a_target_e2e, curve_offset):
    bias, gain = get_accel_boost(sm['selfdriveState'].personality)
    pos = sm['modelV2'].position
    # m/s the plan's average speed over the next 10 s (distance / time) runs ahead of the current speed
    plan_ahead = pos.x[-1] / pos.t[-1] - max(sm['carState'].vEgo, 1.0) if len(pos.x) else PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    gate = np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0]) if curve_offset == 0.0 else 0.0  # clear road ahead, none while slowing for a curve
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)  # drop at once when a slowdown shows up in the plan
    self.bias_filter.update(bias * gate)  # come back slowly once it clears

    gas_boost = gate * gain * max(output_a_target_e2e, 0.0)  # boost gas only while the road ahead is clear, braking is left to the model
    return output_a_target_e2e + gas_boost + self.bias_filter.x
