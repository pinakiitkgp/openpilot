"""Honda radar overlay adapted from Honda-ATM-Testing-pbm f182881. See LICENSE.md."""
import math
import time
from collections import deque

import numpy as np
import raylib_nb as rl

FILL_COLOR = (255, 40, 40, 230)
XCP_FILL_COLOR = (40, 110, 255, 230)
FUSED_FILL_COLOR = (170, 70, 255, 235)
OUTLINE_COLOR = (0, 0, 0, 170)
NO_POINTS = np.empty((0, 2), dtype=np.float64)
# Match Honda radard's snapshot window on CLOCK_MONOTONIC (xcpRadar.monoNs).
XCP_STALE_NS = 200_000_000
XCP_MAX_FUTURE_NS = 60_000_000
FUSE_D_MIN_M = 4.0  # confirm gate around a camera object: |d_xcp - d*(1 + bias)| <= max(FUSE_D_MIN_M, FUSE_D_FRAC * d),
FUSE_D_FRAC = 0.12  # |dy| <= FUSE_Y_M
FUSE_Y_M = 1.0
FUSE_XCP_RANGE_BIAS_FRAC = 0.08  # XCP range of a moving car reads ~8 % longer than the camera object's; removed before gating
FUSE_KEEP_SCALE = 2.0  # a confirmed camera object stays confirmed while any XCP point is inside this multiple of the gate
FUSE_GRACE_NS = XCP_STALE_NS  # confirmation expires with the last supporting sample
FUSE_ENTER_FRAMES = 1  # draws in a row with a point inside the gate before purple
SAME_OBJECT_D_M = 3.0  # an unconfirmed (or later-confirmed) camera object this close to a purple one is not drawn
SAME_OBJECT_Y_M = 1.0
YAW_HISTORY_NS = 3_000_000_000


class YawHistory:
  """Ring buffer of ego yaw rate (rad/s, left turn positive) so a point can be rotated by the yaw since it was read."""

  def __init__(self, maxlen: int = 128):
    self._t: deque[int] = deque(maxlen=maxlen)
    self._w: deque[float] = deque(maxlen=maxlen)

  def add(self, t_ns: int, rate_left: float) -> None:
    if not math.isfinite(rate_left):
      return
    if self._t and t_ns <= self._t[-1]:
      return
    self._t.append(int(t_ns))
    self._w.append(float(rate_left))
    while self._t and self._t[-1] - self._t[0] > YAW_HISTORY_NS:
      self._t.popleft()
      self._w.popleft()

  def angle(self, t0_ns: int, t1_ns: int) -> float:
    """Yaw accumulated over [t0, t1] (rad, left positive). Each sample holds until the next; 0 with no history."""
    if not self._t or t1_ns <= t0_ns:
      return 0.0
    ts, ws = list(self._t), list(self._w)
    total = 0.0
    for i, w in enumerate(ws):
      start = ts[i] if i > 0 else t0_ns  # the first sample is held back to t0
      end = ts[i + 1] if i + 1 < len(ts) else t1_ns  # the last sample is held up to t1
      lo, hi = max(start, t0_ns), min(end, t1_ns)
      if hi > lo:
        total += w * (hi - lo) / 1e9
    return total


def rotate_for_yaw(d: float, y: float, angle_left: float) -> tuple[float, float]:
  """Car-frame (x forward, y left) position of a world-fixed point after the car yawed left by angle_left."""
  c, s = math.cos(angle_left), math.sin(angle_left)
  return d * c + y * s, -d * s + y * c


class _Fusion:
  __slots__ = ("seen_ns", "since_ns", "streak", "support_ns")

  def __init__(self, now_ns: int):
    self.since_ns: int | None = None  # confirmed since (None: not confirmed)
    self.support_ns = now_ns
    self.seen_ns = now_ns
    self.streak = 0


def fuse_gates(cam: np.ndarray, xcp: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """(enter, keep): camera rows x XCP rows, True where the point is inside the confirm / keep gate of the object."""
  gate_d = np.maximum(FUSE_D_MIN_M, FUSE_D_FRAC * cam[:, 0])[:, None]
  dd = np.abs(xcp[None, :, 0] - cam[:, None, 0] * (1.0 + FUSE_XCP_RANGE_BIAS_FRAC))
  dy = np.abs(cam[:, None, 1] - xcp[None, :, 1])
  enter = (dd <= gate_d) & (dy <= FUSE_Y_M)  # NaN rows compare False: never confirm
  keep = (dd <= FUSE_KEEP_SCALE * gate_d) & (dy <= FUSE_KEEP_SCALE * FUSE_Y_M)
  return enter, keep


def _same_object(a: np.ndarray, b: np.ndarray) -> bool:
  return abs(a[0] - b[0]) < SAME_OBJECT_D_M and abs(a[1] - b[1]) < SAME_OBJECT_Y_M


class ConfirmTracker:
  """Purple = a camera object that XCP radar confirms; state is kept per camera trackId.

  A camera object is confirmed after FUSE_ENTER_FRAMES draws with an XCP point inside its gate. It stays confirmed
  while any point is inside FUSE_KEEP_SCALE times the gate, and for FUSE_GRACE_NS after the last one. Any number of
  points may support one object, so there is no pairing to hop between reflections. Confirming changes the color
  only: purple is drawn at the camera position. Points supporting a confirmed object are not drawn; camera objects
  within SAME_OBJECT_* of a purple one are not drawn (the longest-confirmed purple wins). An id unseen for longer
  than the grace starts again unconfirmed.
  """

  def __init__(self):
    self._state: dict[int, _Fusion] = {}

  def clear(self) -> None:
    self._state.clear()

  def update(self, cam_ids, cam: np.ndarray, xcp: np.ndarray, now_ns: int, *, sample_ns: int | None = None):
    """Returns (purple cam indices, red cam indices, blue xcp indices). Indices in neither list are not drawn."""
    cam = np.asarray(cam, dtype=np.float64).reshape(-1, 2)
    xcp = np.asarray(xcp, dtype=np.float64).reshape(-1, 2)
    enter, keep = fuse_gates(cam, xcp)
    # Repainting a cached snapshot must not extend its confirmation.
    support_ns = now_ns if sample_ns is None else sample_ns
    self._state = {c: s for c, s in self._state.items() if now_ns - s.seen_ns <= FUSE_GRACE_NS}
    confirmed = []
    for i, cid in enumerate(cam_ids):
      s = self._state.setdefault(int(cid), _Fusion(now_ns))
      s.seen_ns = now_ns
      if s.since_ns is not None:
        if now_ns - s.support_ns > FUSE_GRACE_NS:
          s.since_ns, s.streak = None, 0
        elif keep[i].any():
          s.support_ns = support_ns
      if s.since_ns is None:
        s.streak = s.streak + 1 if enter[i].any() else 0
        if s.streak >= FUSE_ENTER_FRAMES:
          s.since_ns, s.support_ns = now_ns, support_ns
      if s.since_ns is not None:
        confirmed.append(i)
    purple: list[int] = []
    for i in sorted(confirmed, key=lambda i: (self._state[int(cam_ids[i])].since_ns, int(cam_ids[i]))):
      if not any(_same_object(cam[i], cam[k]) for k in purple):
        purple.append(i)
    confirmed_set = set(confirmed)
    red = [i for i in range(len(cam)) if i not in confirmed_set and not any(_same_object(cam[i], cam[k]) for k in purple)]
    hidden_x = keep[confirmed].any(axis=0) if confirmed else np.zeros(len(xcp), dtype=bool)
    blue = [j for j in range(len(xcp)) if not hidden_x[j]]
    return sorted(purple), red, blue


def project_radar_points(
  d_rel: np.ndarray,
  in_y: np.ndarray,
  path_x: np.ndarray,
  path_z: np.ndarray,
  transform: np.ndarray,
  path_offset_z: float,
  clip_bounds: tuple[float, float, float, float],
  rect_bounds: tuple[float, float, float, float],
) -> np.ndarray:
  """Project radar points into screen space, preserving source order.

  Each point sits on the model path's height at its distance. Points that land outside clip_bounds are dropped;
  the rest are clamped into rect_bounds.
  """
  if d_rel.size == 0 or path_x.size == 0:
    return NO_POINTS

  finite = np.isfinite(d_rel) & np.isfinite(in_y)
  if not np.any(finite):
    return NO_POINTS

  d_rel = d_rel[finite]
  in_y = in_y[finite]

  path_indices = np.searchsorted(path_x, d_rel, side="right") - 1
  path_indices = np.maximum(path_indices, 0)

  line_z = np.zeros(d_rel.shape, dtype=np.float64)
  valid_z = path_indices < path_z.size
  if np.any(valid_z):
    line_z[valid_z] = path_z[path_indices[valid_z]]

  in_z = line_z + float(path_offset_z)

  t = transform.astype(np.float64, copy=False)
  point_w = t[2, 0] * d_rel + t[2, 1] * in_y + t[2, 2] * in_z
  valid_w = np.abs(point_w) >= 1e-6

  x = np.zeros_like(d_rel)
  y = np.zeros_like(d_rel)
  x_num = t[0, 0] * d_rel + t[0, 1] * in_y + t[0, 2] * in_z
  y_num = t[1, 0] * d_rel + t[1, 1] * in_y + t[1, 2] * in_z
  np.divide(x_num, point_w, out=x, where=valid_w)
  np.divide(y_num, point_w, out=y, where=valid_w)

  clip_x, clip_y, clip_xmax, clip_ymax = clip_bounds
  visible = (
    valid_w
    & (x >= clip_x) & (x <= clip_xmax)
    & (y >= clip_y) & (y <= clip_ymax)
  )
  if not np.any(visible):
    return NO_POINTS

  rect_x, rect_y, rect_xmax, rect_ymax = rect_bounds
  return np.column_stack((
    np.clip(x[visible], rect_x, rect_xmax),
    np.clip(y[visible], rect_y, rect_ymax),
  ))


class RadarPoints:
  def __init__(self):
    self.tracker = ConfirmTracker()
    self.yaw = YawHistory()

  def layers(self, status, now):
    if not status.receiving or not -XCP_MAX_FUTURE_NS <= now - status.sampleMonoTime <= XCP_STALE_NS:
      self.tracker.clear()
      return NO_POINTS, NO_POINTS, NO_POINTS
    camera = np.asarray([(p.dRel, p.yRel) for p in status.camera], dtype=float).reshape(-1, 2)
    radar = np.asarray([rotate_for_yaw(p.dRel, p.yRel, self.yaw.angle(p.lateralTime, now))
                        for p in status.radar], dtype=float).reshape(-1, 2)
    ids = [p.id for p in status.camera]
    purple, red, blue = self.tracker.update(ids, camera, radar, now, sample_ns=status.sampleMonoTime)
    return camera[red], radar[blue], camera[purple]

  def draw(self, sm, state, renderer, rect):
    if state is None or not state._has("xcp") or not state.xcp.showPoints or not sm.alive["radarState"]:
      self.tracker.clear()
      return
    path = renderer._path.raw_points
    if not path.size:
      return
    rates = sm["modelV2"].orientationRate.z
    if len(rates):
      self.yaw.add(sm.logMonoTime["modelV2"], -float(rates[0]))
    layers = self.layers(state.xcp, time.monotonic_ns())
    dx, dy = renderer._draw_offset()
    view = (rect.x - dx, rect.y - dy, rect.x + rect.width - dx, rect.y + rect.height - dy)
    colors = (FILL_COLOR, XCP_FILL_COLOR, FUSED_FILL_COLOR)
    for points, color, radius in zip(layers, colors, (5., 3.6, 5.), strict=True):
      if not len(points):
        continue
      screen = project_radar_points(points[:, 0], -points[:, 1] + renderer._camera_offset, path[:, 0], path[:, 2], renderer._car_space_transform,
                                    renderer._path_offset_z, view, view)
      for x, y in screen:
        center = rl.Vector2(float(x + dx), float(y + dy))
        rl.draw_circle_v(center, radius + 1.5, rl.Color(*OUTLINE_COLOR))
        rl.draw_circle_v(center, radius, rl.Color(*color))
