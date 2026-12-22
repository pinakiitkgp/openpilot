"""Faster Lead Takeoff for the upstream (OP) longitudinal planner.

The StarPilot planner (selfdrive/controls/lib/longitudinal_planner.py:101-114, 248-253, 755-775, 829)
raises the cruise cap and floors the final target while a lead departs. The upstream planner
(starpilot/longitudinal/upstream/planner.py) had none of it, so with UseStarPilotLongitudinalPlanner=0
the FasterLeadTakeoff setting only reached longcontrol/controlsd and the car never got the faster
takeoff. This port reuses the StarPilot pieces (lead_takeoff and lead_takeoff_preferences, imported,
not copied) and gives the upstream planner one sample() call and one step() call. With the preference
off both are inert and the planner output is bit-identical to the stock one.
"""
from dataclasses import dataclass
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.starpilot.longitudinal.lead_takeoff import LeadTakeoff, project as project_takeoff
from openpilot.starpilot.longitudinal.enhanced_stop_runtime import standstill_takeoff_light
from openpilot.starpilot.longitudinal.lead_takeoff_preferences import (A_TOTAL_MAX_BP as _TOTAL_MAX_BP, A_TOTAL_MAX_V as _TOTAL_MAX_V,
                                                                      MAX_ACCEL as TAKEOFF_ACCEL_MAX, TAKEOFF_TOTAL_BP, TAKEOFF_TOTAL_MAX)


def takeoff_cap(v_ego, base_cap):
  """StarPilot's get_max_accel(v_ego, faster_takeoffs=True) (longitudinal_planner.py:88-90):
  TAKEOFF_ACCEL_MAX up to 5 m/s, blended back to the base table by 10 m/s."""
  return float(np.interp(v_ego, [5., 10.], [TAKEOFF_ACCEL_MAX, base_cap]))


@dataclass(frozen=True)
class StopPlan:
  """The enhanced_stop.StopPlan fields that lead_takeoff.project reads. The OP planner runs no force stop
  and no stop-light perception, so light_stop_plan fills them the way the StarPilot planner does when
  perception is unavailable."""
  model_ns: int = 0
  forcing: bool = False
  should_stop: bool = False
  takeoff_light_observed: bool = False
  takeoff_light: bool = False


def light_stop_plan(sm, force_stop_plan=None):
  """StarPilot's no-perception path (enhanced_stop_runtime.py, standstill_takeoff_light): at a standstill the
  model's shouldStop and clear horizon say whether a light or stop holds the car. Unknown (None) is not
  observed, which keeps the takeoff blocked; a held car (True) blocks it too. Only a clear model lets it run.
  A Force Stop plan for this frame (an enhanced_stop.StopPlan) adds its forcing and should_stop, which block
  the takeoff while Force Stop holds or commits to a stop, as in the StarPilot planner."""
  light = standstill_takeoff_light(sm['modelV2'], sm['carState'])
  return StopPlan(model_ns=int(sm.logMonoTime['modelV2']), takeoff_light_observed=light is not None,
                  takeoff_light=bool(light), forcing=bool(getattr(force_stop_plan, 'forcing', False)),
                  should_stop=bool(getattr(force_stop_plan, 'should_stop', False)))


def model_y_gate(cp, sm):
  """The StarPilot planner's Model Y takeoff gates (longitudinal_planner.py:248-252)."""
  if cp.carFingerprint != 'TESLA_MODEL_Y':
    return True
  if sm['carState'].leftBlinker or sm['carState'].rightBlinker:
    return False
  return any(lead.present for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo))


class OpLeadTakeoff:
  """The port the upstream planner holds; plannerd passes None to keep the stock code path."""

  def __init__(self, preferences):
    self.preferences = preferences
    self.lead_takeoff = LeadTakeoff()
    self.enabled = False

  def sample(self, cp, sm, now_ns):
    """Faster takeoffs active this frame: the saved preference on and the Model Y gate open.
    `enabled` keeps the raw preference for the step site, which the StarPilot planner guards on it."""
    self.enabled = self.preferences.sample(now_ns)
    if not self.enabled:
      self.lead_takeoff.reset()
      return False
    return model_y_gate(cp, sm)

  def step(self, sm, cp, *, now_ns, drive_id, target, should_stop, faster_takeoffs, v_ego, v_cruise,
           steer_angle, experimental, ceiling, base_cap, mpc_accel, follow_seconds, reset_state,
           fcw, allow_throttle, curve_offset, solution_status, force_stop_plan=None):
    """The StarPilot planner's takeoff site (longitudinal_planner.py:755-773). The OP planner has no
    selected-acceleration or cruise-profile terms and no force stop; the light gate is light_stop_plan."""
    takeoff_max = ceiling if experimental else takeoff_cap(v_ego, base_cap)
    a_total_max = (np.interp(v_ego, TAKEOFF_TOTAL_BP, TAKEOFF_TOTAL_MAX) if faster_takeoffs else
                   np.interp(v_ego, _TOTAL_MAX_BP, _TOTAL_MAX_V))
    a_y = v_ego ** 2 * steer_angle * CV.DEG_TO_RAD / (cp.steerRatio * cp.wheelbase)
    takeoff_max = min(takeoff_max, math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.)), max(0., v_cruise - v_ego))
    frame = project_takeoff(
      sm, cp, now_ns=now_ns, drive_id=drive_id,
      stop_plan=light_stop_plan(sm, force_stop_plan),
      acceleration_max=takeoff_max, mpc_accel=mpc_accel, follow_seconds=follow_seconds,
      blocked=bool(reset_state or fcw or not allow_throttle or curve_offset < 0.0 or solution_status != 0))
    return self.lead_takeoff.step(True, frame, target, should_stop)
