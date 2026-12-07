"""CR-V 5G follow-distance override decoupled from LongitudinalPersonality."""

from __future__ import annotations

import json
import math
import os

from openpilot.common.realtime import DT_MDL

DEFAULT_PATH = "/data/crv_follow_distance.json"
BAR_FOLLOW_SECONDS = (0.95, 1.25, 1.65)
BAR_LABELS = ("Close (0.95s)", "Medium (1.25s)", "Far (1.65s)")
CRV_STOP_DISTANCE_REDUCTION_M = 1.5
CRV_CLUSTER_CENTERING_MPH = 0.25

FAR_FOLLOW_MIN_SPEED = 10.0
FAR_FOLLOW_MIN_TARGET = -0.8
FAR_FOLLOW_RISE_JERK = 1.25
FAR_FOLLOW_FALL_JERK = 2.0
FAR_FOLLOW_MIN_D_M = 25.0
FAR_FOLLOW_MIN_GAP_S = 1.15
FAR_FOLLOW_MIN_TTC_S = 8.0
FAR_FOLLOW_CENTER_Y_M = 1.5
FAR_FOLLOW_URGENT_STOP_M = 4.5


def eligible(cp) -> bool:
  """Enable only for HONDA_CRV_5G with active openpilot longitudinal control."""
  return bool(cp is not None and str(cp.carFingerprint) == 'HONDA_CRV_5G' and
              bool(cp.openpilotLongitudinalControl) and not cp.passive and not cp.dashcamOnly and not cp.notCar)


def _clamp_personality(current_personality: int) -> int:
  return current_personality if current_personality in (0, 1, 2) else 1


def _parse_data(data, base: int) -> int:
  if isinstance(data, dict):
    bar = data.get("bar")
    for_p = data.get("for_personality")
    if bar in (0, 1, 2) and for_p == base:
      return bar
  return base


def read_bar(current_personality: int, *, path: str = DEFAULT_PATH) -> int:
  """Return active follow-distance bar (0=0.95s, 1=1.25s, 2=1.65s) for current_personality."""
  base = _clamp_personality(current_personality)
  try:
    with open(path) as f:
      return _parse_data(json.load(f), base)
  except (OSError, ValueError, TypeError):
    return base


def cycle_bar(current_personality: int, direction: int = -1, *, path: str = DEFAULT_PATH) -> int:
  """Cycle follow-distance bar without altering LongitudinalPersonality."""
  base = _clamp_personality(current_personality)
  new_bar = (read_bar(base, path=path) + direction) % 3
  tmp = path + ".tmp"
  try:
    with open(tmp, "w") as f:
      json.dump({"bar": new_bar, "for_personality": base}, f)
    os.replace(tmp, path)
  except OSError:
    pass
  return new_bar


class CrvFollowDistance:
  """Cached reader for decoupled CR-V 5G follow distance (safe for 20-100 Hz loops)."""

  def __init__(self, cp, path: str = DEFAULT_PATH):
    self.enabled = eligible(cp)
    self.path = path
    self._stamp: tuple[int, int, int] | None = None
    self._data: dict | None = None

  def bar(self, current_personality: int) -> int:
    base = _clamp_personality(current_personality)
    if not self.enabled:
      return base
    try:
      st = os.stat(self.path)
      stamp = (st.st_mtime_ns, st.st_ino, st.st_size)
    except OSError:
      self._stamp = None
      self._data = None
      return base
    if stamp != self._stamp:
      try:
        with open(self.path) as f:
          data = json.load(f)
        self._data = data if isinstance(data, dict) else None
        self._stamp = stamp
      except (OSError, ValueError, TypeError):
        self._data = None
        self._stamp = None
        return base
    return _parse_data(self._data, base)

  def follow_seconds(self, current_personality: int) -> float:
    return BAR_FOLLOW_SECONDS[self.bar(current_personality)]


def _is_urgent_close(lead, v_ego: float, follow_seconds: float) -> bool:
  v_lead = float(lead.vLead)
  closing = max(0.0, v_ego - v_lead)
  desired_gap = (v_ego * v_ego - v_lead * v_lead) / 5.0 + follow_seconds * v_ego + FAR_FOLLOW_URGENT_STOP_M
  return bool(closing >= max(2.0, 0.08 * v_ego) and float(lead.dRel) <= desired_gap + max(8.0, 0.35 * v_ego))


class CrvFarFollowSmoother:
  """Calm steady highway following chatter for HONDA_CRV_5G with instant urgent bypass."""

  def __init__(self, cp, dt: float = DT_MDL):
    self.enabled = eligible(cp)
    self.dt = float(dt)
    self.safe = False

  def reset(self) -> None:
    self.safe = False

  def step(self, *, lead_one, lead_two, v_ego: float, target: float, prev_target: float,
           follow_seconds: float, active: bool) -> float:
    if (not self.enabled or not active or not all(math.isfinite(x) for x in (v_ego, target, prev_target, follow_seconds)) or
        not 0.5 <= follow_seconds <= 3.0 or v_ego < FAR_FOLLOW_MIN_SPEED or target < FAR_FOLLOW_MIN_TARGET):
      self.safe = False
      return float(target)

    leads = [lead for lead in (lead_one, lead_two) if lead is not None and bool(getattr(lead, 'present', False))]
    if not leads:
      self.safe = False
      return float(target)

    for lead in leads:
      if not all(math.isfinite(float(getattr(lead, k))) for k in ('dRel', 'vLead', 'yRel')):
        self.safe = False
        return float(target)

    centered = [lead for lead in leads if abs(float(lead.yRel)) <= FAR_FOLLOW_CENTER_Y_M]
    safe = bool(centered and not any(_is_urgent_close(lead, v_ego, follow_seconds) for lead in leads))
    if safe:
      min_d = max(FAR_FOLLOW_MIN_D_M, FAR_FOLLOW_MIN_GAP_S * v_ego)
      for lead in centered:
        d_rel = float(lead.dRel)
        closing = max(0.0, v_ego - float(lead.vLead))
        if d_rel < min_d or (closing > 0.1 and d_rel / closing < FAR_FOLLOW_MIN_TTC_S):
          safe = False
          break

    was_safe = self.safe
    self.safe = safe
    if not (safe and was_safe):
      return float(target)

    return float(min(prev_target + FAR_FOLLOW_RISE_JERK * self.dt,
                     max(prev_target - FAR_FOLLOW_FALL_JERK * self.dt, target)))
