PERSONALITIES = ("aggressive", "standard", "relaxed", "econ")
LOW_SPEED_JERK_BP = (2.0, 5.0)

SCALAR_FIELDS = {
  "comfort_brake": (2.5, 2.0, 3.0),
  "stop_distance": (6.0, 4.5, 7.5),
  "low_speed_jerk_scale": (1.0, 1.0, 2.0),
}
LEAD_FIELDS = {
  "m1_anchor": (1.0, 0.0, 1.0),
  "m1_alead_escape": (1.0, 0.5, 2.0),
  "m2_w_max": (0.0, 0.0, 1.0),
  "m2_alead_deadband": (0.5, 0.3, 1.0),
  "m2_drel_gate": (40.0, 20.0, 80.0),
  "m3_b_eff_max": (2.5, 2.5, 4.5),
  "m3_alead_gate": (-0.5, -2.0, -0.3),
}
STOPPING_FIELDS = {
  "l2_enable": (1.0, 0.0, 1.0),
  "hold_accel": (-0.6, -1.0, -0.3),
  "phase_switch_v": (0.15, 0.05, 0.5),
  "proximity_scale_m": (8.0, 2.0, 20.0),
  "pitch_margin": (1.0, 0.0, 2.0),
}

CRUISE_SCALE_COUNT = 4
DEFAULT_CRUISE_SCALE = (1.0,) * CRUISE_SCALE_COUNT
CRUISE_SCALE_RANGE = (0.5, 1.5)
FOLLOW_OFFSET_RANGE = (-0.35, 0.5)
JERK_FACTOR_RANGE = (0.2, 3.0)
JERK_FACTOR_KEYS = ("a_change", "j_ego")



def _field_defaults(fields):
  return {name: spec[0] for name, spec in fields.items()}


class LongTune:
  def __init__(self, log_fn=None):
    self._set_defaults()

  def _set_defaults(self) -> None:
    for name, (default, _, _) in SCALAR_FIELDS.items():
      setattr(self, name, default)
    self.a_cruise_max_scale = DEFAULT_CRUISE_SCALE
    self.t_follow_offsets = {}
    self._jerk_overrides = {}
    self.lead_consumption = _field_defaults(LEAD_FIELDS)
    self.stopping = _field_defaults(STOPPING_FIELDS)
    self.active = False

  def t_follow_offset(self, personality_name):
    return self.t_follow_offsets.get(personality_name, 0.0)

  def jerk_factors(self, personality_name, default):
    overrides = self._jerk_overrides.get(personality_name)
    if overrides is None:
      return default
    return tuple(overrides.get(key, default[index]) for index, key in enumerate(JERK_FACTOR_KEYS))
