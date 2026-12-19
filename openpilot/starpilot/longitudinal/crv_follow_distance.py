"""Independent following-gap selection for the fifth-generation Honda CR-V."""

import json
import os
import threading

from openpilot.common.utils import atomic_write

DEFAULT_PATH = "/data/crv_follow_distance.json"
FOLLOW_SECONDS = (1.25, 1.45, 1.75)


def eligible(cp, *, configuration_longitudinal=False):
  return bool(getattr(cp, "carFingerprint", None) == "HONDA_CRV_5G" and
              (getattr(cp, "openpilotLongitudinalControl", False) or configuration_longitudinal) and
              getattr(cp, "passive", None) is False and getattr(cp, "dashcamOnly", None) is False and getattr(cp, "notCar", None) is False)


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


class CrvGapDisplay:
  """Read the planner's saved selection off the 100 Hz control loop. Only the HUD uses this cache."""

  def __init__(self, cp):
    self.selection = CrvFollowDistance(cp)
    self._bar = self.selection.selected_bar()
    self._stop = threading.Event()

  def bars(self, personality: int) -> int:
    bar = self._bar
    return (personality if bar is None else bar) + 1

  def start(self):
    threading.Thread(target=self._run, name="crv-gap-display", daemon=True).start()

  def _run(self):
    while not self._stop.wait(.1):
      self._bar = self.selection.selected_bar()

  def close(self):
    self._stop.set()


def hud_bars(cp, control) -> int:
  """Mirror the actual Honda HUD command on the comma screen. Zero keeps the usual widget behavior."""
  if eligible(cp):
    count = getattr(getattr(control, "hudControl", None), "leadDistanceBars", 0)
    if type(count) is int and 1 <= count <= len(FOLLOW_SECONDS):
      return count
  return 0
