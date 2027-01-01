"""Staging preferences in sunnypilot's typed Params store, separate from the other planners."""

from openpilot.common.params import Params

KEY = "PbmStagingCurveBrakingAssist"
COMFORT_KEY = "PbmStagingCurveComfortTenths"
STOCK_CURVE_SLOWDOWN_KEY = "PbmStagingStockCurveSlowdown"
COMFORT_DEFAULT = 2.5
COMFORT_MIN_TENTHS = 15
COMFORT_MAX_TENTHS = 32


class CurveBrakingAssistPreferences:
  def __init__(self, params: Params):
    self.params = params

  def enabled(self) -> bool:
    return self.params.get_bool(KEY)

  def comfort(self) -> float:
    tenths = self.params.get(COMFORT_KEY)
    if type(tenths) is not int:
      return COMFORT_DEFAULT
    return min(max(tenths, COMFORT_MIN_TENTHS), COMFORT_MAX_TENTHS) / 10.

  def stock_curve_slowdown_enabled(self) -> bool:
    return self.params.get(STOCK_CURVE_SLOWDOWN_KEY, return_default=True) is True
