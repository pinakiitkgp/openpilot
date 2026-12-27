"""Saved angle-mode settings (Min Steer Speed, Steering Angle Rate Limit, Follow Wheel During Override) for opendbc's Honda angle mode
(opendbc/car/honda/meps/modified_eps.py), refreshed
once a second."""
import math
import time

from opendbc.car.honda.meps.modified_eps import ANGLE_RATE_LIMIT_MAX_DEG_S, DEFAULT_SETTINGS, ModifiedEpsSettings

REFRESH_NS = 1_000_000_000


def _number(params, key, fallback, lo, hi):
  try:
    value = float(params.get(key, return_default=True))
  except (TypeError, ValueError, OverflowError, RuntimeError):
    return fallback
  return min(max(value, lo), hi) if math.isfinite(value) else fallback


def _flag(params, key, fallback):
  # like _number: an unset key reads as its registry default (get_bool would read it as off), and a store that cannot
  # answer leaves the built-in default
  try:
    value = params.get(key, return_default=True)
  except (TypeError, ValueError, OverflowError, RuntimeError):
    return fallback
  if value is None:
    return fallback
  if isinstance(value, (bytes, str)):
    return value in (b"1", "1")
  return bool(value)


def read_settings(params, follow_car: bool = False) -> ModifiedEpsSettings:
  # follow_car: Follow Wheel During Override is read only for the car it was validated on (the Accord, controller_extensions.py);
  # every other angle-mode car runs with it off whatever is saved
  d = DEFAULT_SETTINGS
  return ModifiedEpsSettings(
    min_steer_speed_mph=int(_number(params, "HondaMinSteerSpeed", d.min_steer_speed_mph, 0, 45)),
    angle_rate_limit_deg_s=min(_number(params, "HondaEpsAngleRateLimit", d.angle_rate_limit_deg_s, 0.0, ANGLE_RATE_LIMIT_MAX_DEG_S),
                               ANGLE_RATE_LIMIT_MAX_DEG_S),
    override_follow=bool(follow_car) and _flag(params, "HondaEpsOverrideFollow", True),
  )


class ModifiedEpsPreferences:
  def __init__(self, params, clock=time.monotonic_ns, follow_car: bool = False):
    self.params = params
    self.clock = clock
    self.follow_car = bool(follow_car)
    self.value = read_settings(params, self.follow_car)
    self.read_ns = clock()
    self.background = False

  def refresh_settings(self) -> None:
    """card's settings thread: from the first call on, the control loop only uses the last value and never reads the files."""
    self.background = True
    self.value = read_settings(self.params, self.follow_car)

  def current(self) -> ModifiedEpsSettings:
    if self.background:
      return self.value
    now = self.clock()
    if now - self.read_ns >= REFRESH_NS:
      self.value = read_settings(self.params, self.follow_car)
      self.read_ns = now
    return self.value
