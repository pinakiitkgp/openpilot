"""Presentation of the settings only the StarPilot planner consumes.

Pure module, no UI imports: the shared key list, notes and label mapping
for the grayed-out presentation and the refusing apply paths. Saved values
are never changed by it.
"""

from dataclasses import replace

from openpilot.starpilot.longitudinal.curve_braking_assist_preferences import (
  COMFORT_KEY as CURVE_COMFORT_KEY,
  KEY as CURVE_BRAKING_ASSIST_KEY,
  STOCK_CURVE_SLOWDOWN_KEY,
)
from openpilot.starpilot.longitudinal.planner_selection import read_selection
from openpilot.starpilot.longitudinal.profile_document import PERSONALITY_PROFILES_PARAM
from openpilot.starpilot.longitudinal.profile_preferences import NAMES, SCALARS

NOTE = "Only with the StarPilot planner"
STOCK_ONLY_NOTE = "Only with the stock planner"
PARTIAL_NOTE = "Partly works without the StarPilot planner"

# Row keys that do nothing (or less than they say) with the upstream planner.
# ForceStops, SetSpeedAssist, CoastDownhills and DownhillSpeedSurplus are deliberately absent: they apply to both planners.
# lane_change:close_gap and lane_change:close_gap_seconds are absent too: upstream/lane_change_gap_port.py runs them on
# the upstream planner (not under ICBM, which always plans with the StarPilot planner).
SP_ONLY_KEYS = frozenset((
  "ConvergeToSetSpeed",
  "RelaxedPersonalityBoost", "StandardPersonalityBoost", "AggressivePersonalityBoost", "TrafficPersonalityBoost",
  "RelaxedPersonalityBoostStrength", "StandardPersonalityBoostStrength", "AggressivePersonalityBoostStrength",
  "GentleCurveSlowdown",
  "CustomPersonalities", PERSONALITY_PROFILES_PARAM,
  *(key for name in NAMES for key in SCALARS[name]),
  "LeadApproachBuffer",
  "CurveSpeedController", "CurveSpeedControllerNoLead", "CurveComfortFloor",
  "GreenLightAlert", "LeadDepartingAlert",
))
SP_PARTIAL_KEYS = frozenset({"FasterLeadTakeoff"})
STOCK_ONLY_KEYS = frozenset((CURVE_BRAKING_ASSIST_KEY, CURVE_COMFORT_KEY, STOCK_CURVE_SLOWDOWN_KEY))
# Wheel button actions that only the StarPilot planner performs (Force coast 2 and Pulse and glide 14 run on the upstream planner
# too, via upstream/wheel_coast_port.py); their stored
# numbers and apply mapping stay unchanged, only the displayed label gains a suffix.
SP_ONLY_BUTTON_ACTIONS = frozenset({6, 7})


def starpilot_planner_selected(params) -> bool:
  """The saved planner preference exactly as planner_selection.py reads it:
  the saved value, its default when unset, unreadable treated as the default."""
  return read_selection(params).starpilot


def sp_planner_notes(rows, starpilot_selected):
  """Snapshot post-pass: gray out StarPilot-only rows and note the partial one
  while the upstream planner is selected. Idempotent; a no-op with the
  StarPilot planner. Saved values and sources are never changed.
  starpilot_selected is a bool or a zero-argument callable; the callable is only
  called when a row is affected, so other pages read no extra params."""
  if not any(row.key in SP_ONLY_KEYS or row.key in SP_PARTIAL_KEYS or row.key in STOCK_ONLY_KEYS for row in rows):
    return rows
  if callable(starpilot_selected):
    starpilot_selected = starpilot_selected()
  if starpilot_selected:
    if not any(row.key in STOCK_ONLY_KEYS for row in rows):
      return rows
    return [replace(row, available=False, reason=STOCK_ONLY_NOTE) if row.key in STOCK_ONLY_KEYS else row for row in rows]
  result = []
  for row in rows:
    if row.key in SP_ONLY_KEYS:
      result.append(replace(row, available=False, reason=NOTE))
    elif row.key in SP_PARTIAL_KEYS:
      reason = row.reason
      if reason and PARTIAL_NOTE not in reason:
        reason = reason + " " + PARTIAL_NOTE
      elif not reason:
        reason = PARTIAL_NOTE
      result.append(replace(row, reason=reason))
    else:
      result.append(row)
  return result


def button_action_label(name: str, code: int, starpilot_selected: bool) -> str:
  """Displayed wheel button action label; stored action numbers are unchanged."""
  if not starpilot_selected and code in SP_ONLY_BUTTON_ACTIONS:
    return f"{name} (StarPilot planner)"
  return name
