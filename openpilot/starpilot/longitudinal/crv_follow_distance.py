"""Independent following-gap selection for the fifth-generation Honda CR-V."""

import json
import os

from openpilot.common.utils import atomic_write

DEFAULT_PATH = "/data/crv_follow_distance.json"
FOLLOW_SECONDS = (1.25, 1.45, 1.75)


def eligible(cp, *, configuration_longitudinal=False):
  return bool(cp is not None and cp.carFingerprint == "HONDA_CRV_5G" and
              (cp.openpilotLongitudinalControl or configuration_longitudinal) and
              not cp.passive and not cp.dashcamOnly and not cp.notCar)


class CrvFollowDistance:
  def __init__(self, cp, path=None):
    self.enabled = eligible(cp)
    self.path = DEFAULT_PATH if path is None else os.fspath(path)
    self._stamp = None
    self._bar = None

  def selected_bar(self):
    if not self.enabled:
      return None
    try:
      stat = os.stat(self.path)
      stamp = (stat.st_ino, stat.st_mtime_ns, stat.st_size)
      if stamp != self._stamp:
        with open(self.path, encoding="utf-8") as source:
          data = json.load(source)
        bar = data.get("bar") if isinstance(data, dict) else None
        self._bar = bar if type(bar) is int and 0 <= bar < len(FOLLOW_SECONDS) else None
        self._stamp = stamp
    except (OSError, ValueError):
      self._stamp = self._bar = None
    return self._bar

  def follow_seconds(self):
    bar = self.selected_bar()
    return FOLLOW_SECONDS[bar] if bar is not None else None

  def cycle(self, personality):
    if not self.enabled:
      return
    bar = self.selected_bar()
    next_bar = ((personality if bar is None else bar) - 1) % len(FOLLOW_SECONDS)
    with atomic_write(self.path, encoding="utf-8", overwrite=True) as destination:
      json.dump({"bar": next_bar}, destination)
