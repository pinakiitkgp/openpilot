"""PBM Curve Braking Assist preference storage compatible with the upstream device Params library."""

import math
from pathlib import Path

from openpilot.starpilot.saved_source import read_saved

KEY = "CurveBrakingAssist"
COMFORT_KEY = "CurveComfort"
STOCK_CURVE_SLOWDOWN_KEY = "StockCurveSlowdown"
COMFORT_DEFAULT = 2.5
COMFORT_MIN = 1.5
COMFORT_MAX = 3.2
COMFORT_STEP = 0.1


def clamp_comfort(value: object) -> float:
  try:
    number = float(value)
  except (TypeError, ValueError, OverflowError):
    return COMFORT_DEFAULT
  if not math.isfinite(number):
    return COMFORT_DEFAULT
  return min(max(number, COMFORT_MIN), COMFORT_MAX)


class CurveBrakingAssistPreferences:
  """Share the Params lock, keeping PBM-only keys outside native clearAll's unknown-key sweep."""

  def __init__(self, params):
    self.params = params
    namespace = Path(params.get_param_path("SetSpeedAssist")).parent
    self.root = namespace.parent
    self.paths = {
      KEY: self.root / f".pbm-{namespace.name}-{KEY}",
      COMFORT_KEY: self.root / f".pbm-{namespace.name}-{COMFORT_KEY}",
      STOCK_CURVE_SLOWDOWN_KEY: self.root / f".pbm-{namespace.name}-{STOCK_CURVE_SLOWDOWN_KEY}",
    }

  def get_param_path(self, key: str) -> str:
    return str(self.paths[key]) if key in self.paths else self.params.get_param_path(key)

  def enabled(self) -> bool:
    raw, readable = read_saved(self, KEY, 8)
    return readable and raw == b"1"

  def comfort(self) -> float:
    raw, readable = read_saved(self, COMFORT_KEY, 16)
    if not readable or raw is None:
      return COMFORT_DEFAULT
    try:
      return clamp_comfort(raw.decode("utf-8").strip())
    except (UnicodeDecodeError, ValueError, OverflowError):
      return COMFORT_DEFAULT

  def stock_curve_slowdown_enabled(self) -> bool:
    raw, readable = read_saved(self, STOCK_CURVE_SLOWDOWN_KEY, 8)
    # Defaults On on a fresh install (matching stock openpilot); malformed/unreadable disables it safely.
    return readable and raw in (None, b"1")
