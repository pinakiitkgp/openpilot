"""Startup-only CR-V settings. The offroad editor and both control processes share validation."""
import json
import math

from opendbc.car.honda.pbm_long import Mode
from openpilot.common.params import Params
from openpilot.nrdr.features.longitudinal.long_tune import LongTune, PERSONALITIES

TUNE_KEYS = {Mode.MVL: "PbmMvlTune", Mode.BOSCH_A: "PbmBoschTune"}
RESET_KEYS = {Mode.STANDARD: "PbmResetStandard", Mode.MVL: "PbmResetMvl", Mode.BOSCH_A: "PbmResetBosch"}
ADAPTIVE_KEYS = {Mode.MVL: "PbmMvlAdaptive", Mode.BOSCH_A: "PbmBoschAdaptive"}
ADAPTIVE_RESET_KEYS = {Mode.MVL: "PbmResetMvlAdaptive", Mode.BOSCH_A: "PbmResetBoschAdaptive"}
STOP_LIMITS = {
  "stop_accel": (-2., -3.5, -1.),
  "stopping_decel_rate": (.3, .1, 2.),
  "v_ego_stopping": (.5, .1, 1.5),
}


def load_tune(mode, params=None):
  params = params if params is not None else Params()
  try:
    data = params.get(TUNE_KEYS[mode])
  except (ValueError, TypeError, RuntimeError, OverflowError, RecursionError):
    data = None
  return DriveTune(mode, data)


class DriveTune(LongTune):
  """Use the NRDR file format without polling a file while driving."""
  def __init__(self, mode, data=None):
    super().__init__()
    self.mode = mode
    data = data if isinstance(data, dict) else {}
    if data:
      self._apply(data)
    for name, (default, lo, hi) in STOP_LIMITS.items():
      if mode == Mode.MVL and name == "stopping_decel_rate":
        default = 1.
      if mode == Mode.MVL and name == "v_ego_stopping":
        default = .3
      value = data.get(name)
      setattr(self, name, value if type(value) in (float, int) and lo <= value <= hi else default)
      if name in data and getattr(self, name) != value:
        self.rejected += (name,)
    # PBM's 6 m native solver term and 1.25 s minimum remain in force.
    self.stop_distance = max(6., self.stop_distance)
    self.t_follow_offsets = {p: max(1.25 - base, self.t_follow_offset(p))
                             for p, base in zip(PERSONALITIES, (1.25, 1.45, 1.75, 2.25), strict=True)}

  def settings(self):
    # Serialize normalized fields only. Missing jerk overrides retain the mode's own defaults.
    values = {
      "a_cruise_max_scale": list(self.a_cruise_max_scale),
      "t_follow_offsets": dict(self.t_follow_offsets),
      "jerk_factors": {p: dict(v) for p, v in self._jerk_overrides.items()},
      "low_speed_jerk_scale": self.low_speed_jerk_scale,
      "stop_distance": self.stop_distance,
      "comfort_brake": self.comfort_brake,
      **{k: getattr(self, k) for k in STOP_LIMITS},
    }
    if self.mode == Mode.BOSCH_A:
      values.update(stopping=dict(self.stopping), lead_consumption=dict(self.lead_consumption))
    return values

  def mvl_costs(self, personality, default, speed):
    change, jerk = self.jerk_factors(PERSONALITIES[personality], (default, default))
    weight = min(1., max(0., (5. - speed) / 3.)) if math.isfinite(speed) else 0.
    factor = 1. + weight * (self.low_speed_jerk_scale - 1.)
    return change * factor, jerk * factor


def import_tune(mode, path):
  """Validate the entire file before offering to replace a working profile."""
  with path.open("rb") as f:
    raw = f.read(65537)
  if len(raw) > 65536:
    raise ValueError("Oversize profile")
  data = json.loads(raw.decode("utf-8"))
  if not isinstance(data, dict):
    raise ValueError("Expected an NRDR profile")
  tune = DriveTune(mode, data)
  normalized = tune.settings()
  if not data.keys() & normalized.keys() or tune.rejected:
    raise ValueError("Invalid settings for this controller")
  return normalized
