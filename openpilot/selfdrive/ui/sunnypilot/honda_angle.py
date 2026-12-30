"""Shared settings for Honda AnglePTM. Changes apply on the next car start."""
from typing import NamedTuple

from opendbc.car.honda.meps.angle_profiles import angle_profile
from opendbc.car.honda.values import HondaFlags


def available(cp) -> bool:
  return bool(cp is not None and cp.brand == "honda" and cp.flags & HondaFlags.EPS_MODIFIED
              and not cp.dashcamOnly and angle_profile(cp))


MODE_KEY = "HondaMepsAngleMode"
MODE_DESCRIPTION = ("Experimental steering for a verified AnglePTM EPS. Requires live build 0x15 or 0x16. "
                    "When off, the stock torque controller is used. Changes apply on the next car start.")


class Option(NamedTuple):
  key: str
  title: str
  maximum: int
  step: int
  unit: str
  zero: str
  description: str

  def label(self, value: int) -> str:
    return f"{value} {self.unit}" if value else self.zero


OPTIONS = (
  Option("HondaMinSteerSpeed", "Minimum steer speed", 25, 1, "mph", "0 mph",
         "Below this speed steering stays in standby. Zero permits steering at a stop."),
  Option("HondaEpsAngleRateLimit", "Steering angle rate limit", 170, 10, "°/s", "Off",
         "Caps the target trajectory rate. Off retains the controller and Panda limits."),
  Option("HondaAngleLookaheadMs", "Steering prediction time", 400, 5, "ms", "Automatic",
         "Sets the lateral horizon for timed action models. Automatic keeps the model timing."),
)
