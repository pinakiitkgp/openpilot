"""Low-pass for the lead distance / speed numbers on the car screen. Pure Python, no raylib.

Measured on route 0000011e: radarState.leadOne.radar is True on only 45.5% of present frames, vision dRel jumps
1.19 m per frame (p90) against 0.125 m for radar, and the source flips 3.7 times a minute with a 4.3 m median step.
The numbers therefore follow the lead whatever the source, smoothed harder while vision supplies them."""
import math

TAU_RADAR = 0.5       # s
TAU_VISION = 1.0      # s
DT_MAX = 0.2          # s, a stalled frame must not let the raw value through
RESET_GAP = 1.0       # s without a lead before the next one starts from its raw value
SLEW_WINDOW = 0.5     # s after a source flip during which the distance rate is limited
SLEW_RATE = 15.0      # m/s
VISION_ALPHA = 0.55   # numbers draw at this opacity (same colour) while vision, not radar, supplies them


class LeadDisplayFilter:
  def __init__(self):
    self.reset()

  def reset(self):
    self._d = self._v = None
    self._last_t = None      # time of the last present frame
    self._radar = None
    self._flip_t = None

  @property
  def display_alpha(self) -> float:
    """Opacity 0..1 for the numbers: full on radar, VISION_ALPHA when the lead is vision-only."""
    return 1.0 if self._radar in (None, True) else VISION_ALPHA

  def update(self, present: bool, radar: bool, d_rel: float, v_lead: float, t: float):
    """One frame. Returns (distance m, speed m/s) to display, or None when there is no lead to show."""
    if present and not (math.isfinite(d_rel) and math.isfinite(v_lead)):
      present = False
    if not present:
      if self._last_t is not None and t - self._last_t > RESET_GAP:
        self.reset()
      return None
    radar = bool(radar)
    if self._d is None:
      self._d, self._v, self._radar, self._last_t, self._flip_t = d_rel, v_lead, radar, t, None
      return self._d, self._v
    dt = min(max(t - self._last_t, 0.0), DT_MAX)
    if radar != self._radar:
      self._radar, self._flip_t = radar, t
    alpha = 1.0 - math.exp(-dt / (TAU_RADAR if radar else TAU_VISION))
    d = self._d + alpha * (d_rel - self._d)
    if self._flip_t is not None and t - self._flip_t < SLEW_WINDOW:
      limit = SLEW_RATE * dt
      d = self._d + max(-limit, min(limit, d - self._d))
    self._d, self._v, self._last_t = d, self._v + alpha * (v_lead - self._v), t
    return self._d, self._v
