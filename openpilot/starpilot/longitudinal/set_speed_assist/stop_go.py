"""Optional low-speed limits for Set Speed Assist on the fifth-generation CR-V."""
import numpy as np

from openpilot.common.constants import CV
from openpilot.starpilot.longitudinal.bosch_a_stop_gap import STANDSTILL_V

KEY = "CrvPersonalizedStopGo"

# Rounded manual speeds at 0, 1, 2, 3 and 5 seconds from first motion.
# Use the interval averages at their midpoint speeds, never a timed launch.
_SECONDS = np.array([0., 1., 2., 3., 5.])
_FOLLOW = np.array([0., 2.7, 6.7, 9.6, 15.]) * CV.MPH_TO_MS
_CLEAR = np.array([0., 4.1, 8.6, 12.1, 18.]) * CV.MPH_TO_MS


def _pace(speeds):
  return (speeds[1:] + speeds[:-1]) / 2., np.diff(speeds) / np.diff(_SECONDS)


_FOLLOW_PACE = _pace(_FOLLOW)
_CLEAR_PACE = _pace(_CLEAR)
_RISE_SCALE = _FOLLOW[1:] / _CLEAR[1:]


def limit(speed: float, following: bool, model: float, candidate: float, rise_jerk: float, full_speed: float) -> tuple[float, float]:
  """Only trim assistance. Blend in after standstill and out after the last following sample."""
  weight = float(np.interp(speed, [STANDSTILL_V, _FOLLOW_PACE[0][0], _FOLLOW[-1], full_speed], [0., 1., 1., 0.]))
  pace = float(np.interp(speed, *(_FOLLOW_PACE if following else _CLEAR_PACE)))
  if following:
    # Use the relative pace of the two departures as a conservative rise-rate multiplier.
    scale = float(np.interp(speed, _FOLLOW[1:], _RISE_SCALE))
    rise_jerk *= 1. - weight * (1. - scale)
  excess = max(0., candidate - max(model, pace))
  return max(model, candidate - weight * excess), rise_jerk
