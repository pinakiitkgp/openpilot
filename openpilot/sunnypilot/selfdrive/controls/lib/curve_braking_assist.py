"""Stock-planner Curve Braking Assist: supplements model braking on sharp curves and exit ramps.

Port of Honda-ATM-Testing-pbm f182881d, openpilot/starpilot/longitudinal/curve_braking_assist.py.
"""

from collections import deque
from enum import Enum, auto
import math
import time
import numpy as np

from opendbc.car.interfaces import ACCEL_MIN
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.curve_speed import LOOKAHEAD_TIME, MAX_LAT_ACCEL
from openpilot.sunnypilot.selfdrive.controls.lib.curve_braking_assist_preferences import (
  COMFORT_DEFAULT,
  CurveBrakingAssistPreferences,
)

TIGHT_CURVATURE = 0.003        # 1/m (~333 m radius)
MIN_CURVE_CURVATURE = 0.0015   # 1/m (~667 m radius)
ENTRY_LAT_ACCEL = MAX_LAT_ACCEL  # 2.8 m/s^2
ENTRY_WINDOW_FRAMES = 5
ENTRY_MIN_HITS = 3
ENTRY_WINDOW_NS = 300_000_000  # 300 ms
MODEL_MAX_AGE_NS = 300_000_000 # 300 ms
APPROACH_DECEL = 0.3           # m/s^2
APPROACH_TAU = 1.5             # s
DELAY_MARGIN_S = 0.25          # s
MIN_KINEMATIC_DIST_M = 12.0    # m
MIN_EGO_SPEED_MPS = 3.0        # m/s
ENGAGE_MARGIN_MPS2 = 0.05      # m/s^2
JERK_DOWN = 1.2                # m/s^3
JERK_UP = 2.5                  # m/s^3
POLL_INTERVAL_S = 1.0          # s
ORIGIN_ROUNDOFF_M = 1e-6       # m


def _finite(value: object) -> bool:
  if isinstance(value, bool) or not isinstance(value, (int, float)):
    return False
  try:
    return math.isfinite(value)
  except OverflowError:
    return False


def _extract_geometry(model) -> tuple[list[float], list[float]] | None:
  """Return (arc_lengths, curvatures) from modelV2, or None if invalid."""
  try:
    xs = list(model.position.x)
    vs = list(model.velocity.x)
    rs = list(model.orientationRate.z)
    if len(xs) < 2 or not (len(xs) == len(vs) == len(rs)):
      return None
    if (any(not _finite(x) for x in xs) or
        any(not _finite(v) or v < 0.0 for v in vs) or
        any(not _finite(r) for r in rs)):
      return None

    x0 = float(xs[0])
    if -ORIGIN_ROUNDOFF_M <= x0 < 0.0:
      x0 = 0.0
    elif x0 < 0.0:
      return None
    xs[0] = x0

    raw_y = getattr(model.position, 'y', None)
    if raw_y is not None:
      ys = list(raw_y)
      if len(ys) != len(xs) or any(not _finite(y) for y in ys):
        return None
      # Cumulative 2D path arc length keeps >90-degree cloverleaf/loop paths monotonic
      # when car-frame x bends back, while still rejecting true path reversals.
      arc = [x0]
      prev_dx, prev_dy = 1.0, 0.0
      for i in range(1, len(xs)):
        dx = float(xs[i]) - float(xs[i - 1])
        dy = float(ys[i]) - float(ys[i - 1])
        step = math.hypot(dx, dy)
        if step > 0.0:
          if dx * prev_dx + dy * prev_dy < 0.0:
            return None
          prev_dx, prev_dy = dx, dy
        arc.append(arc[-1] + step)
    else:
      arc = [float(x) for x in xs]
      if any(b < a for a, b in zip(arc, arc[1:], strict=False)):  # noqa: RUF007 (keep Honda ATM geometry unchanged)
        return None

    curvs = [min(abs(float(r)) / float(v), 0.1) if v >= MIN_EGO_SPEED_MPS else 0.0
             for r, v in zip(rs, vs, strict=True)]
    return arc, curvs
  except (AttributeError, TypeError, ValueError, OverflowError):
    return None


def stock_curve_high_lat(model, roll: float) -> bool:
  """Non-mutating check matching stock CurveSpeed's >= 2.8 m/s^2 6 s forecast for accel safeguards."""
  try:
    if not _finite(roll):
      return False
    for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
      if t < LOOKAHEAD_TIME and abs(v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll) >= MAX_LAT_ACCEL:
        return True
  except (AttributeError, TypeError, ValueError, OverflowError):
    return False
  return False


class CurveFrame(Enum):
  INVALID = auto()
  FIRST = auto()
  NEW = auto()
  REPEAT = auto()


class CurveBrakingAssist:
  """Supplements stock planner E2E braking on sharp curves and exit ramps."""

  def __init__(self, dt: float = DT_MDL, params=None):
    self.dt = dt
    if params is None:
      try:
        params = Params()
      except Exception:
        params = None
    self._prefs = CurveBrakingAssistPreferences(params) if params is not None else None
    self.enabled = False
    self.comfort_lat = COMFORT_DEFAULT
    self.stock_curve_slowdown = True
    self._last_poll = -math.inf
    self.entry_hits: deque[tuple[int, bool]] = deque(maxlen=ENTRY_WINDOW_FRAMES)
    self.reset()

  def poll(self, now_s: float | None = None) -> tuple[bool, float]:
    now = time.monotonic() if now_s is None else now_s
    if now - self._last_poll >= POLL_INTERVAL_S:
      self._last_poll = now
      if self._prefs is None:
        self.enabled = False
        self.comfort_lat = COMFORT_DEFAULT
        self.stock_curve_slowdown = True
      else:
        self.enabled = self._prefs.enabled()
        self.comfort_lat = self._prefs.comfort()
        self.stock_curve_slowdown = self._prefs.stock_curve_slowdown_enabled()
    return self.enabled, self.comfort_lat

  def stock_curve_slowdown_enabled(self) -> bool:
    self.poll()
    return self.stock_curve_slowdown

  def reset(self) -> None:
    self.last_model_ns = 0
    self.last_eof_ns = 0
    self.frame_status = CurveFrame.INVALID
    self._reset_braking()

  def _reset_braking(self) -> None:
    self.entry_hits.clear()
    self.curve_sustained = False
    self.active = False
    self.a_target = 0.0
    self.last_delta = 0.0

  def _observe_frame(self, sm, now_ns: int | None) -> CurveFrame:
    """One freshness decision for both curve controllers, even with assist off."""
    model_ns = (getattr(sm, 'logMonoTime', None) or {}).get('modelV2', 0)
    if (not (getattr(sm, 'valid', None) or {}).get('modelV2', False) or
        not (getattr(sm, 'alive', None) or {}).get('modelV2', False) or
        type(model_ns) is not int or model_ns <= 0 or model_ns < self.last_model_ns):
      return CurveFrame.INVALID

    now = model_ns if now_ns is None else now_ns
    if not 0 <= now - model_ns <= MODEL_MAX_AGE_NS:
      return CurveFrame.INVALID

    # Camera EOF uses BOOTTIME. Compare only with prior EOF, never with MONOTONIC.
    # Republishing the same camera sample cannot extend its original lifetime.
    eof_ns = getattr(sm['modelV2'], 'timestampEof', 0)
    if eof_ns and eof_ns < self.last_eof_ns:
      return CurveFrame.INVALID
    if model_ns == self.last_model_ns or (eof_ns and eof_ns == self.last_eof_ns):
      return CurveFrame.REPEAT if now - self.last_model_ns <= MODEL_MAX_AGE_NS else CurveFrame.INVALID

    first = not self.last_model_ns or model_ns - self.last_model_ns > ENTRY_WINDOW_NS
    self.last_model_ns = model_ns
    self.last_eof_ns = eof_ns
    return CurveFrame.FIRST if first else CurveFrame.NEW

  def _output(self, a_e2e: float) -> tuple[float, bool]:
    out = min(a_e2e, self.a_target) if self.active else a_e2e
    self.last_delta = out - a_e2e
    return out, self.last_delta < -1e-4

  def update(self, sm, *, a_e2e: float, a_prev: float, v_cruise: float,
             reset_state: bool, is_e2e: bool, now_ns: int | None = None) -> tuple[float, bool]:
    self.poll()
    self.frame_status = self._observe_frame(sm, now_ns)
    if not self.enabled or self.frame_status == CurveFrame.INVALID:
      self._reset_braking()
      return a_e2e, False

    cs = sm['carState']
    sd = sm['selfdriveState']
    cc = sm['carControl']
    ctrl = sm['controlsState']
    v_ego = float(cs.vEgo)
    # Honda ATM uses sd.experimentalMode here. Staging always includes the model candidate
    # with openpilot longitudinal control and has retired that selfdriveState field.
    if (reset_state or not is_e2e or not sd.enabled or not cc.longActive or
        ctrl.forceDecel or cs.gasPressed or cs.brakePressed or cs.standstill or
        v_ego < MIN_EGO_SPEED_MPS or
        not all(_finite(x) for x in (a_e2e, a_prev, v_cruise, v_ego))):
      self._reset_braking()
      return a_e2e, False

    if self.frame_status == CurveFrame.REPEAT:
      return self._output(a_e2e)
    if self.frame_status == CurveFrame.FIRST:
      self._reset_braking()

    geom = _extract_geometry(sm['modelV2'])
    if geom is None:
      self._reset_braking()
      return a_e2e, False

    arc, curvs = geom
    peak_k = max(curvs)
    qualifies = (peak_k >= TIGHT_CURVATURE) or (peak_k * v_ego * v_ego >= ENTRY_LAT_ACCEL)
    model_ns = self.last_model_ns
    self.entry_hits.append((model_ns, qualifies))
    sustained = sum(hit for ns, hit in self.entry_hits if model_ns - ns < ENTRY_WINDOW_NS) >= ENTRY_MIN_HITS
    self.curve_sustained = sustained

    a_req = 0.0
    if sustained:
      for s, k in zip(arc, curvs, strict=True):
        if k < MIN_CURVE_CURVATURE:
          continue
        v_goal = math.sqrt(self.comfort_lat / k)
        if v_goal < v_ego:
          v_env = math.sqrt(v_goal * v_goal + 2.0 * APPROACH_DECEL * s)
          a_app = (v_env - v_ego) / APPROACH_TAU if v_env < v_ego else 0.0
          eff_d = s - DELAY_MARGIN_S * v_ego
          if eff_d >= MIN_KINEMATIC_DIST_M:
            a_kin = (v_goal * v_goal - v_ego * v_ego) / (2.0 * eff_d)
          else:
            a_kin = (v_goal - v_ego) / APPROACH_TAU
          a_i = min(a_app, a_kin)
          if a_i < a_req:
            a_req = a_i

    a_req = max(ACCEL_MIN, min(0.0, a_req))

    braking_needed = a_req < -1e-4
    if not self.active:
      if sustained and braking_needed and a_req < a_e2e - ENGAGE_MARGIN_MPS2:
        self.active = True
        self.a_target = min(a_e2e, a_prev, 0.0)
      else:
        self.a_target = 0.0
        self.last_delta = 0.0
        return a_e2e, False

    target_now = a_req if braking_needed else max(a_e2e, 0.0)
    self.a_target = float(np.clip(target_now, self.a_target - JERK_DOWN * self.dt, self.a_target + JERK_UP * self.dt))

    if not braking_needed and self.a_target >= a_e2e - 1e-3:
      self.active = False
      self.a_target = 0.0
      self.last_delta = 0.0
      return a_e2e, False

    return self._output(a_e2e)
