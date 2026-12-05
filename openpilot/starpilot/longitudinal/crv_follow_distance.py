"""CR-V 5G follow-distance override decoupled from LongitudinalPersonality."""

from __future__ import annotations

import json
import os

DEFAULT_PATH = "/data/crv_follow_distance.json"
BAR_FOLLOW_SECONDS = (1.25, 1.45, 1.75)
BAR_LABELS = ("Close (1.25s)", "Medium (1.45s)", "Far (1.75s)")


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
  """Return active follow-distance bar (0=1.25s, 1=1.45s, 2=1.75s) for current_personality."""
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
