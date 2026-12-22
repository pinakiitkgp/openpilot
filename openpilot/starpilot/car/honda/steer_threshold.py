"""Honda steer-threshold learner (opendbc/car/honda/steer_threshold_learner.py, ported from mvl-boston/opendbc c950f161): the toggle.

Toggle: HondaSteerThresholdLearner, default OFF, read once at startup. On, CarState gets a learner that raises a multiplier on
the stock STEER_THRESHOLD when the torque sensor chatters through it (HondaSteerThresholdFactorParams, persisted). Only the
stock-threshold steeringPressed path uses it; the MEPS angle-mode path never does. Off, steeringPressed is unchanged.
"""
from opendbc.car.honda.steer_threshold_learner import HondaSteerThresholdLearner

TOGGLE_KEY = "HondaSteerThresholdLearner"


def enabled(params=None) -> bool:
  """The saved toggle; an unreadable or unregistered key reads as the default (off)."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    value = params.get(TOGGLE_KEY, return_default=True)
  except Exception:
    return False
  return False if value is None else bool(value)


def make_learner(params) -> HondaSteerThresholdLearner:
  return HondaSteerThresholdLearner(params.get, params.put)
