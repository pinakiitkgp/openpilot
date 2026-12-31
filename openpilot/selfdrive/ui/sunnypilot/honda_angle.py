"""Shared settings for Honda AnglePTM."""
from typing import NamedTuple

from opendbc.car.honda.meps.angle_profiles import angle_profile
from opendbc.car.honda.values import HondaFlags


def available(cp) -> bool:
  return bool(cp is not None and cp.brand == "honda" and cp.flags & HondaFlags.EPS_MODIFIED
              and not cp.dashcamOnly and angle_profile(cp))


def can_edit_angle(state, *, dynamic=False) -> bool:
  if not available(state.CP) or state.engaged:
    return False
  if state.is_offroad():
    return True
  if not dynamic or not state.received_since_started("carState") or not state.sm.all_checks(["carState"]):
    return False
  cs = state.sm["carState"]
  return cs.canValid and not cs.canTimeout and cs.standstill and cs.gearShifter == "park"


MODE_KEY = "HondaMepsAngleMode"
MODE_DESCRIPTION = ("Experimental. Defaults on for a recognized AnglePTM EPS. Requires live build 0x15 or 0x16. " +
                    "When off, the stock torque controller is used. Changes apply on the next car start.")


class Option(NamedTuple):
  key: str
  title: str
  maximum: int
  step: int
  unit: str
  zero: str
  description: str
  dynamic: bool = False

  def label(self, value: int) -> str:
    return f"{value} {self.unit}" if value else self.zero


OPTIONS = (
  Option("HondaMinSteerSpeed", "Minimum steer speed", 25, 1, "mph", "0 mph",
         "Below this speed steering stays in standby. Zero permits steering at a stop. Updates without a restart.", dynamic=True),
  Option("HondaEpsAngleRateLimit", "Steering angle rate limit", 170, 10, "°/s", "Off",
         "Caps the target trajectory rate. Off retains the controller and Panda limits. Updates without a restart.", dynamic=True),
  Option("HondaAngleLookaheadMs", "Steering prediction time", 400, 5, "ms", "Automatic",
         "Sets the lateral horizon for timed action models. Automatic keeps the model timing. Applies on the next car start."),
)
