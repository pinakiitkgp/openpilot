"""Close lane-change gap for the OP ("upstream") planner.

The StarPilot planner (selfdrive/controls/lib/longitudinal_planner.py) runs LaneChangeGap (longitudinal/lane_change_gap.py) on a
GapFrame projected from the same messages, with the saved policy that LaneGapPreferences samples about once a second, and hands
the shorter follow time to its MPC. This module hosts the same preferences for the OP plannerd, unchanged; the OP planner
(upstream/planner.py update(lane_change_policy=)) runs the same LaneChangeGap (same ramp 0.6 / 4.0 per second, same
LEAD_BRAKE_ABORT, same freshness gates) and passes the result to the OP MPC (upstream/mpc.py update(follow_seconds=)), which only
ever takes it when it is shorter than the personality's follow time.

Inputs are the same as the StarPilot path: radarState leadOne/leadTwo (present, aLeadK), which on this car already carry the
XCP-assisted values radard publishes when XCP Radar Assist (with its lead policy) pair a target, stamped by radarState's own
logMonoTime (radar_ns, 250 ms freshness gate). No lead is removed or ignored; only the MPC follow time moves.

Switch: the saved lane_change:close_gap setting (inside LaneGapPreferences; default On). create() returns None, and plannerd stays
exactly as before, on the ICBM planner (which the StarPilot planner always owns) and on a car without openpilot longitudinal.
"""

from openpilot.starpilot.longitudinal.lane_change_gap import LaneGapPreferences


class LaneChangeGapPort:
  def __init__(self, params):
    self.preferences = LaneGapPreferences(params)

  def sample(self, now_ns: int):
    """The saved LaneChangePolicy for LongitudinalPlanner.update(lane_change_policy=), or None while Close lane-change gap is off,
    unreadable or invalid."""
    return self.preferences.sample(now_ns)


def create(params, cp, *, icbm: bool = False) -> LaneChangeGapPort | None:
  if icbm or not cp.openpilotLongitudinalControl:
    return None
  return LaneChangeGapPort(params)
