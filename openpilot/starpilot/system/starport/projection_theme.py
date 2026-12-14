"""Car-screen look for Android Auto kept from the owner's build: wheel mode badge, lead badge, rainbow road, long chips.

The set-speed/limit card, edge and side glow, and the Accept / Decline buttons are upstream's (7.1.0) and are not here."""

import math
import time
import weakref
from dataclasses import dataclass, replace
from pathlib import Path


from openpilot.starpilot.ui.raylib import rl

from openpilot.starpilot.system.starport.projection_layout import CEM_GAUGE_COLUMN_Y
from openpilot.starpilot.ui.large_speed_geometry import cruise_size
from openpilot.starpilot.ui.onroad_customization import placement, rgba, widget_size
from openpilot.starpilot.ui.onroad_state import AlertSize, horizon_wheel_center
from openpilot.starpilot.ui.onroad_large_widgets import wheel_box
from openpilot.starpilot.ui.presentation import FontRole
from openpilot.starpilot.ui.long_state import ICBM_SET_SPEED_SCALE
from openpilot.starpilot.ui.unified_speed_presentation import resolve_unified_speed


ORANGE = rl.Color(255, 140, 30, 255)
RED = rl.Color(235, 40, 50, 255)
YELLOW = rl.Color(255, 205, 0, 255)
LEAD_YELLOW = rl.Color(255, 196, 36, 255)
BLUE = rl.Color(40, 130, 255, 255)
GREEN = rl.Color(40, 200, 90, 255)
LABEL = rl.Color(176, 168, 255, 255)

ROAD_STYLE = {'pathMode': 'rainbow'}


def road_style(saved):
  return {**ROAD_STYLE, **saved}

def experimental_in_effect(state) -> bool:
  """The mode the car is in, as the comma screen's own mode label and edge colour read it (ui/onroad.py driving_mode_description)."""
  from openpilot.starpilot.conditional_mode.policy import ModeChoice
  mode = getattr(state, 'conditional_effective', None)
  if mode is not None:
    return bool(mode.effective_experimental)
  return bool(getattr(state, 'experimental_enabled', False) and getattr(state, 'conditional_configured', None) in (None, ModeChoice.STOCK))


class ModeBadge:
  """The comma's wheel badge position: upstream's chill wheel, or upstream's experimental icon while experimental is in effect."""

  def __init__(self, wheel, asset_directory):
    self.wheel, self.asset_directory, self._experimental = wheel, Path(asset_directory), None
    self._experimental_failed = False

  @property
  def _texture(self):
    return self.wheel._texture

  @_texture.setter
  def _texture(self, value):
    self.wheel._texture = value

  def _experimental_texture(self):
    """The comma's experimental icon from selfdrive/assets/icons (7.1.0 ships it outside onroad-assets.json); None if unavailable."""
    if self._experimental is None and not self._experimental_failed:
      try:
        path = self.asset_directory / 'icons/experimental.png'
        image = rl.load_image(str(path)) if path.is_file() else None
        if image is not None:
          try:
            if rl.is_image_valid(image) and image.width > 0 and image.height > 0:
              rl.image_resize(image, 144, 144)
              texture = rl.load_texture_from_image(image)
              if texture.id != 0:
                self._experimental = texture
          finally:
            rl.unload_image(image)
      except Exception:
        self._experimental = None
      if self._experimental is None:
        self._experimental_failed = True  # plain wheel from here on; never raise from a render path
    return self._experimental

  def render(self, content, state):
    if not experimental_in_effect(state) or self._experimental_texture() is None:
      self.wheel.render(content, state)
      return
    alpha = 255 if getattr(state, 'experimental_available', True) else 180  # ExpButton's dim: a tap does nothing without openpilot long
    if getattr(state, 'horizon_layout', False):
      # Horizon (7.1.0): the wheel is a bare icon at horizon_wheel_center, with no card circle behind it.
      cx, cy = horizon_wheel_center(state)
      size = widget_size(state.customization, 'large', 'steering_wheel')[0] * 104 / 192
      rl.draw_texture_pro(self._experimental_texture(), rl.Rectangle(0, 0, 144, 144), rl.Rectangle(cx - size / 2, cy - size / 2, size, size),
                          rl.Vector2(0, 0), 0, rl.Color(255, 255, 255, alpha))
      return
    box = wheel_box(content, state)
    size = box.width
    rl.draw_circle(int(box.x + size / 2), int(box.y + size / 2), size / 2, rl.Color(*rgba(state.customization, 'cardFill', 'large', 'steering_wheel')))
    rl.draw_texture_pro(self._experimental_texture(), rl.Rectangle(0, 0, 144, 144), rl.Rectangle(box.x + size / 8, box.y + size / 8, size * .75, size * .75),
                        rl.Vector2(0, 0), 0, rl.Color(255, 255, 255, alpha))

  def close(self):
    if self._experimental is not None and rl.is_window_ready():
      rl.unload_texture(self._experimental)
    self._experimental = None
    self.wheel.close()


def overlay(fonts, content, state, lead_present, lead=None, trend=None, personality=None, lane_state='off', long_label=None,
            max_text=None, cue=None, road=None):
  """What the owner's build draws over the onroad view: the LEAD badge and the long chips."""
  appearance = getattr(state, 'appearance', None)
  if appearance is not None and appearance.show_lead_indicator:
    avoid, anchor = badge_placement(state, content)
    lead_badge(fonts, content, lead_present, lead, trend, personality=personality, avoid=avoid, anchor=anchor,
               lane_state=lane_state, cue=cue, lead_speed=lead_speed_of(lead), road=road)
  draw_long_chips(fonts, content, state, long_label, max_text)


LEAD_TEAL = rl.Color(70, 220, 160, 255)
LEAD_RED = rl.Color(255, 64, 56, 255)
STOPPING, SLOWING = 'stopping', 'slowing'  # lead badge cues, set by the CEM gauge
CUE_COLORS = {STOPPING: LEAD_RED, SLOWING: LEAD_YELLOW}
CUE_FADE = .25                 # s: a cue fades in, out and cross-fades over this long
CUE_PULSE = {SLOWING: (1.2, .6), STOPPING: (2., .45)}  # (Hz, glow alpha at the trough as a share of the peak)
CUE_LAMP_ALPHA = 150           # peak alpha of the red glow over each tail lamp while stopping
_cue_state = {'levels': {SLOWING: 0., STOPPING: 0.}, 'last': None}
CAR_BODY = rl.Color(214, 220, 232, 255)
CAR_SHADE = rl.Color(150, 158, 175, 255)
CAR_GLASS = rl.Color(28, 32, 44, 255)
CAR_LIGHT = rl.Color(248, 250, 253, 255)
CAR_LOW = rl.Color(122, 130, 148, 255)
GLASS_TOP = rl.Color(92, 104, 128, 255)
TIRE = rl.Color(14, 16, 20, 255)
TAIL_DIM = rl.Color(170, 30, 36, 255)
STEADY, BRAKING, PULLING_AWAY = 'steady', 'braking', 'pulling_away'


@dataclass(frozen=True)
class LeadView:
  d_rel: float     # m to the lead
  v_rel: float     # m/s, + when the lead pulls away
  a_lead: float    # m/s^2, the radar's filtered lead acceleration
  v_ego: float = 0.  # m/s
  v_lead_xcp: float = math.nan  # m/s, the lead's own speed from the XCP radar RAM (vEgo + slot vRel), NaN = none


class LeadTrend:
  """Braking / pulling away / steady, held long enough that a noisy radar acceleration does not flicker the badge.

  The acceleration is the lead's own speed differenced and smoothed (time constant TAU). That speed comes from the
  XCP radar RAM when xcpd matched the lead (20 Hz raw radar speed), else from vEgo + vRel. Until TAU of history
  exists, the radar's aLeadK stands in. Red needs -0.7 m/s^2 or harder for 0.3 s and clears above -0.35 m/s^2
  (lowered from -1.0 / -0.5 / 0.4 s, Peter 2026-12-01); teal needs speeding up and the gap opening for 0.6 s.
  Either clears only after 0.8 s back in the dead band."""
  BRAKE_ON, BRAKE_OFF = -.7, -.35
  AWAY_ON, AWAY_OFF, AWAY_GAP = .6, .25, .5
  ENTER = {BRAKING: .3, PULLING_AWAY: .6}
  LEAVE = .8
  TAU = .4  # s, low-pass on the differenced lead speed
  MAX_DT = .5  # s, a longer gap between frames restarts the estimate

  def __init__(self, clock=time.monotonic):
    self.clock = clock
    self.state = STEADY
    self._candidate, self._since = STEADY, None
    self._v, self._t, self._a, self._hist = None, None, None, 0.

  def reset(self):
    self.state, self._candidate, self._since = STEADY, STEADY, None
    self._v, self._t, self._a, self._hist = None, None, None, 0.

  def _accel(self, lead: LeadView, now: float) -> float:
    v = lead.v_lead_xcp if math.isfinite(lead.v_lead_xcp) else lead.v_ego + lead.v_rel
    if not math.isfinite(v) or self._t is None or not 0. < now - self._t <= self.MAX_DT:
      self._v, self._t, self._a, self._hist = v, now, None, 0.
      return lead.a_lead
    dt = now - self._t
    raw = (v - self._v) / dt
    k = dt / (self.TAU + dt)
    self._a = raw if self._a is None else self._a + k * (raw - self._a)
    self._v, self._t, self._hist = v, now, self._hist + dt
    return self._a if self._hist >= self.TAU else lead.a_lead

  def update(self, lead: LeadView | None) -> str:
    if lead is None or not all(math.isfinite(v) for v in (lead.a_lead, lead.v_rel)):
      self.reset()
      return self.state
    now = self.clock()
    a = self._accel(lead, now)
    braking = a <= (self.BRAKE_OFF if self.state == BRAKING else self.BRAKE_ON)
    away = (a >= (self.AWAY_OFF if self.state == PULLING_AWAY else self.AWAY_ON) and
            lead.v_rel >= (0. if self.state == PULLING_AWAY else self.AWAY_GAP))
    wanted = BRAKING if braking else PULLING_AWAY if away else STEADY
    if wanted == self.state:
      self._candidate, self._since = wanted, None
      return self.state
    if wanted != self._candidate or self._since is None:
      self._candidate, self._since = wanted, now
    # braking replaces pulling away (or steady) as soon as it qualifies; anything else waits out LEAVE first
    wait = self.ENTER[wanted] if wanted != STEADY else self.LEAVE
    if self.state != STEADY and wanted != BRAKING:
      wait = max(wait, self.LEAVE)
    if now - self._since >= wait:
      self.state, self._since = wanted, None
    return self.state


def gap_bars(personality) -> int:
  """1-3 bars under the car for the following-distance setting, like the Honda cluster's own distance bars:
  aggressive 1, standard 2, relaxed 3. They used to show the time gap to the lead, which at low speed stays near
  2 s even for a close car, so the bars sat at 3 (or 2 when stopped) however close the lead was (Peter, 2026-10-29)."""
  # ui_state holds the capnp ordinal (aggressive 0, standard 1, relaxed 2); a reader may also hold the name
  name = {0: 'aggressive', 1: 'standard', 2: 'relaxed'}.get(personality, str(personality)) if isinstance(personality, int) \
    else str(personality)
  return 1 if name == 'aggressive' else 3 if name == 'relaxed' else 2


def _mix(a, b, t):
  return rl.Color(int(a.r + (b.r - a.r) * t), int(a.g + (b.g - a.g) * t), int(a.b + (b.b - a.b) * t), int(a.a + (b.a - a.a) * t))


def _fade(color, alpha):
  return rl.Color(color.r, color.g, color.b, int(alpha))


def _rounded(points, radius, segments=5):
  """Convex polygon with each corner filleted; radius is one value or one per corner."""
  out = []
  for i, (px, py) in enumerate(points):
    r = radius[i] if isinstance(radius, (list, tuple)) else radius
    ends = []
    for qx, qy in (points[i - 1], points[(i + 1) % len(points)]):
      d = math.hypot(qx - px, qy - py) or 1.
      t = min(r, d / 2) / d
      ends.append((px + (qx - px) * t, py + (qy - py) * t))
    (sx, sy), (ex, ey) = ends
    for k in range(segments + 1):
      t = k / segments
      out.append(((1 - t) ** 2 * sx + 2 * t * (1 - t) * px + t * t * ex, (1 - t) ** 2 * sy + 2 * t * (1 - t) * py + t * t * ey))
  return out


def _shade(*stops):
  """Vertical gradient through (y, color) stops."""
  def at(y):
    if y <= stops[0][0]:
      return stops[0][1]
    for (y0, c0), (y1, c1) in zip(stops, stops[1:], strict=False):
      if y <= y1:
        return _mix(c0, c1, (y - y0) / max(y1 - y0, 1e-6))
    return stops[-1][1]
  return at


FILL_BANDS = 6  # a vertical gradient is drawn as this many flat-colour bands (the 7.1.0 native helper has no per-vertex colour)


def _clip_y(points, low, high):
  """The part of a convex polygon between two y values (Sutherland-Hodgman against the two horizontal edges)."""
  for inside, cut in ((lambda p: p[1] >= low, low), (lambda p: p[1] <= high, high)):
    out = []
    for p, q in zip(points, points[1:] + points[:1]):
      if inside(p):
        out.append(p)
      if inside(p) != inside(q) and q[1] != p[1]:
        t = (cut - p[1]) / (q[1] - p[1])
        out.append((p[0] + (q[0] - p[0]) * t, cut))
    points = out
    if not points:
      break
  return points


def _fill(points, color_at):
  """Convex polygon (either winding) with a vertical colour gradient, drawn as FILL_BANDS flat bands of triangles.

  The 7.1.0 native helper dropped rl_color4ub / RL_TRIANGLES, so per-vertex colour is gone; each band takes the colour
  at its middle. rlgl culls back faces, so every triangle is wound clockwise on screen (negative shoelace with y down):
  _lane_line's quads are wound the other way, and their fill was culled and looked hollow (2026-11-30)."""
  points = list(points)
  if sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1])) < 0:
    points.reverse()
  if not callable(color_at) and len(points) >= 3:  # a plain colour, not a gradient: one triangle fan, no clipping into bands
    color = color_at
    first = rl.Vector2(*points[0])
    for i in range(1, len(points) - 1):
      rl.draw_triangle(first, rl.Vector2(*points[i + 1]), rl.Vector2(*points[i]), color)
    return
  top, bottom = min(y for _, y in points), max(y for _, y in points)
  bands = FILL_BANDS if bottom > top else 1
  for band in range(bands):
    low, high = top + (bottom - top) * band / bands, top + (bottom - top) * (band + 1) / bands
    part = _clip_y(points, low, high) if bands > 1 else points
    if len(part) < 3:
      continue
    mx, my = sum(x for x, _ in part) / len(part), sum(y for _, y in part) / len(part)
    color = color_at((low + high) / 2)
    for i in range(len(part)):
      (x1, y1), (x2, y2) = part[(i + 1) % len(part)], part[i]
      rl.draw_triangle(rl.Vector2(mx, my), rl.Vector2(x1, y1), rl.Vector2(x2, y2), color)


def _glow(x: float, y: float, radius: float, inner, outer) -> None:
  # raylib_nb takes a Vector2 centre on every backend (the pyray-era int fallback is gone).
  rl.draw_circle_gradient(rl.Vector2(x, y), radius, inner, outer)


# Rear view of Peter's Crystal Black Civic Sport, rendered from the 3D model in tools/head_unit/civic
# (render_lead_sprites.py): tail lamps dim, and the same frame with the brake lamps lit.
LEAD_SPRITE_DIR = Path(__file__).parents[2] / 'ui/assets'
LEAD_SPRITE, LEAD_SPRITE_BRAKE = 'lead_civic.png', 'lead_civic_brake.png'
SPRITE_CAR_WIDTH = .898        # share of the sprite's width that is the car (the rest is rim light and shadow)
SPRITE_GROUND = .814           # tyre contact, as a share of the sprite's height
SPRITE_LAMPS = ((.152, .457), (.844, .457))
# The dark lower-corner blocks of the rear view (wheel arch and tyre), (x0, y0, x1, y1) as shares of the sprite,
# measured from the alpha/darkness of lead_civic.png: left x .08-.20, right x .80-.92, y .685-.795.
SPRITE_TIRES = ((.080, .685, .200, .795), (.800, .685, .920, .795))
TIRE_PASSES_PER_M = .3         # tread stripe passes per metre the lead travels (~2 m rolling circumference, ~0.6 stripes/rev visual)
TIRE_MAX_PASSES = 6.           # stripe passes per second at most, so 20-60 fps never strobes or aliases (0.1-0.3 passes/frame)
TIRE_STRIPES = 4               # stripes visible over a tire's height
TIRE_DARK, TIRE_LIGHT = rl.Color(0, 0, 0, 80), rl.Color(150, 156, 168, 46)
TIRE_MAX_DT = .1               # s: longest step the phase integrates; a longer gap (not drawn) just resumes
_tire_state = {'phase': 0., 'last': None}
BAR_FILL = rl.Color(236, 240, 246, 230)
SPRITE_TINT = rl.Color(255, 255, 255, 255)  # rl.WHITE is a tuple in some pyray builds; _fade needs a Color

# Following-distance road, in depth units from the near edge (1) away from us; on screen everything scales by 1/z.
GAP_STEP = .45                 # one bar plus the space after it
BAR_DEPTH = GAP_STEP * .4
CAR_CLEAR = .06                # space between the last bar and the car's tyres
ROAD_FAR = 1 + 3 * GAP_STEP + .25
CARD_CLEARANCE = 24            # px kept between the badge's road and the speed card (2026-10-29 photo: the near bar
                               # and left lane line ran into the card's right edge on the 800x480 car screen)

# Sprite textures live in the graphics context. The fonts are made per context and closed before it is destroyed, so
# a cache keyed on them never hands an old texture to a newer context (Android Auto reconnects make a new one).
_sprites = weakref.WeakKeyDictionary()
SPRITE_CACHE = 6


def _load_sprite(path, width):
  """The sprite shrunk once on the CPU to the width it is drawn at; None if it cannot be loaded."""
  if not path.is_file():
    return None
  image = rl.load_image(str(path))
  try:
    if not rl.is_image_valid(image) or image.width <= 0 or image.height <= 0:
      return None
    rl.image_resize(image, width, max(1, round(image.height * width / image.width)))
    texture = rl.load_texture_from_image(image)
  finally:
    rl.unload_image(image)  # raylib frees NULL data as a no-op
  if texture.id == 0:
    return None
  rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
  return texture


def lead_sprite(fonts, name, width):
  """Texture of `name` exactly `width` px wide for this graphics context, or None to draw the vector car instead."""
  try:
    cache = _sprites.setdefault(fonts, {})
    key = (name, int(width))
    if key not in cache:
      if len(cache) >= SPRITE_CACHE:  # the content size changed: drop the oldest size
        old = cache.pop(next(iter(cache)))
        if old is not None:
          rl.unload_texture(old)
      cache[key] = None  # a load that raises is not retried every frame
      if key[1] > 0:
        cache[key] = _load_sprite(LEAD_SPRITE_DIR / name, key[1])
    return cache[key]
  except Exception:
    return None



CUE_ALPHA_MIN = .6             # fainter sprite pixels (ground shadow ~.38, rim light) are not the car body
CUE_STROKE = .065              # solid outline width, as a share of the car's width
CUE_GLOW = .22                 # how far the soft glow reaches beyond the car, same units
CUE_GLOW_PEAK = .75            # glow opacity right at the stroke's edge


def _blur(a, sigma):
  """Separable gaussian blur of a float 2D array (same size, zero outside)."""
  import numpy as np
  r = max(1, int(math.ceil(3 * sigma)))
  k = np.exp(-(np.arange(-r, r + 1) ** 2) / (2. * sigma * sigma))
  k /= k.sum()
  for axis in (0, 1):
    p = np.pad(a, [(r, r) if i == axis else (0, 0) for i in range(2)])
    a = sum(k[i] * np.take(p, np.arange(i, i + a.shape[axis]), axis=axis) for i in range(2 * r + 1))
  return a


def cue_silhouette_parts(alpha, width):
  """(stroke, glow, pad): the outline's two float layers (0..1, padded all round by `pad` px) so the glow can pulse
  while the stroke stays solid. The stroke hugs the car's alpha edge; the glow fades outward from it."""
  import numpy as np
  stroke = max(2., width * CUE_STROKE)
  reach = max(6., width * CUE_GLOW)
  pad = int(math.ceil(stroke + reach * 1.6)) + 2
  h, w = alpha.shape
  mask = np.zeros((h + 2 * pad, w + 2 * pad), np.float32)
  mask[pad:pad + h, pad:pad + w] = alpha >= CUE_ALPHA_MIN * 255
  # stroke: the car's mask dilated by a disc (shifted maxima, anti-aliased by a 1 px blur); glow: that, blurred wide
  r = int(math.ceil(stroke))
  solid = mask.copy()
  for dy in range(-r, r + 1):
    for dx in range(-r, r + 1):
      if 0 < dx * dx + dy * dy <= stroke * stroke:
        np.maximum(solid, np.roll(np.roll(mask, dy, 0), dx, 1), out=solid)
  edge = np.clip(_blur(solid, .7) * 1.15, 0., 1.)
  glow = CUE_GLOW_PEAK * np.clip(_blur(solid, reach / 2.4) * 2., 0., 1.)
  return edge, glow, pad


def _white(a):
  import numpy as np
  out = np.empty(a.shape + (4,), np.uint8)
  out[..., :3] = 255
  out[..., 3] = np.clip(a * 255 + .5, 0, 255).astype(np.uint8)
  return out


def cue_silhouette(alpha, width):
  """White RGBA array (uint8, padded all round) holding the car's silhouette outline: a solid stroke hugging the alpha
  edge plus a soft glow fading outward. Drawn tinted behind the sprite, it traces the car, not a box. Returns
  (array, pad): `pad` px of margin on every side."""
  import numpy as np
  edge, glow, pad = cue_silhouette_parts(alpha, width)
  return _white(np.maximum(edge, glow)), pad


def _upload(arr):
  import numpy as np
  image = rl.gen_image_color(arr.shape[1], arr.shape[0], rl.BLANK)
  try:
    texture = rl.load_texture_from_image(image)
  finally:
    rl.unload_image(image)
  if texture.id == 0:
    return None
  rl.update_texture(texture, np.ascontiguousarray(arr))
  rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
  return texture


def _load_silhouette(path, width):
  """(glow texture, pad, stroke texture) for the cue outline of the sprite at `width` px, or None when it cannot be built."""
  from PIL import Image
  if not path.is_file():
    return None
  import numpy as np
  im = Image.open(path).convert('RGBA')
  im = im.resize((width, max(1, round(im.height * width / im.width))), Image.BILINEAR)
  edge, glow, pad = cue_silhouette_parts(np.asarray(im)[..., 3], width * SPRITE_CAR_WIDTH)
  glow_tex = _upload(_white(glow))
  if glow_tex is None:
    return None
  stroke_tex = _upload(_white(edge))
  if stroke_tex is None:
    rl.unload_texture(glow_tex)
    return None
  return glow_tex, pad, stroke_tex


def lead_silhouette(fonts, name, width):
  """Cached (glow texture, pad, stroke texture) for the lead sprite, or None (no outline) if it cannot be built."""
  try:
    cache = _sprites.setdefault(fonts, {})
    key = ('cue', name, int(width))
    if key not in cache:
      if len(cache) >= SPRITE_CACHE * 2:
        old = cache.pop(next(iter(cache)))
        if old is not None:
          for tex in ((old[0], old[2]) if isinstance(old, tuple) else (old,)):
            rl.unload_texture(tex)
      cache[key] = None  # a failed build is not retried every frame
      if key[2] > 0:
        cache[key] = _load_silhouette(LEAD_SPRITE_DIR / name, key[2])
    return cache[key]
  except Exception:
    return None


SPRITE_ASPECT = 247 / 256       # lead_civic.png height over width


def badge_extent(content):
  """(top, bottom) of the badge's drawn ink at its home slot, over all three distance settings: the lane lines' far end
  or the car roof on top, the near lane edge or the tyres at the bottom. Reserve this much height so it never collides."""
  tops, bottoms = [], []
  for personality in ('aggressive', 'standard', 'relaxed'):
    g = badge_geometry(content, personality)
    sprite_h = round(g['car_width'] / SPRITE_CAR_WIDTH) * SPRITE_ASPECT
    roof = g['car_ground'] - sprite_h * SPRITE_GROUND
    tops.append(min(g['y'](ROAD_FAR), roof))
    bottoms.append(max(g['y'](1) + max(1.5, g['unit'] * .085) / 2, roof + sprite_h))
  return min(tops), max(bottoms)


def card_rect(state):
  """(left, top, right, bottom) of upstream's speed card as placed, or None while it is hidden or switched off."""
  if resolve_unified_speed(state).mode == 'hidden':
    return None
  saved = placement(state.customization, 'large', 'cruise_limits')
  if not saved.get('enabled', True):
    return None
  width, height = cruise_size(saved, state.customization)
  return saved['x'], saved['y'], saved['x'] + width, saved['y'] + height


def badge_anchor(state, content):
  """Car screen: the badge sits directly under the speed card, left ink edge on the card's, with the same gap above and
  below it as the curve gauge default below (card -> badge -> gauge -> exit button spaced evenly), or None with no card."""
  card = card_rect(state)
  if card is None:
    return None
  top, bottom = badge_extent(content)
  gap = max(CARD_CLEARANCE, (CEM_GAUGE_COLUMN_Y - card[3] - (bottom - top)) / 2)
  return card[0], card[3] + gap


def badge_placement(state, content):
  """(avoid, anchor) for the lead badge: pinned under the speed card, or free-floating with no card."""
  return card_rect(state), badge_anchor(state, content)


def badge_geometry(content, personality, avoid=None, anchor=None):
  """Where the lead badge draws, like the Honda cluster's distance display: the road runs away from us and the lead
  car sits just past the last bar, so it is close and large at 1 bar and further away and smaller at 3. If its spot
  overlaps `avoid` (the speed card's rect), it slides sideways off the card rather than drawing over it.
  `anchor` = (left, top) pins the badge's drawn ink instead (left edge of the lane lines, top of the highest ink over all
  three distance settings), which is how the car screen stacks it under the speed card; `avoid` is then moot."""
  unit = content.width * .05
  w = unit * 1.25
  cx, top = content.x + content.width * .28, content.y + content.height * .12
  horizon, depth = top - w * .2, w * 2.
  bars = gap_bars(personality)
  lane = w * 1.15

  def y(z):
    return horizon + depth / z

  if anchor is not None:
    cx = anchor[0] + lane + max(1.5, unit * .085) / 2
    horizon += anchor[1] - badge_extent(content)[0]
    avoid = None
  if avoid is not None:
    # widest at the near edge (lane lines plus half their stroke); the top is the highest car roof over all three
    # settings, so the badge does not hop sideways when the distance setting changes
    half = lane + max(1.5, unit * .085) / 2
    roofs = [y(z) - w * 1.7 / z * 1.1 for z in (1 + n * GAP_STEP + CAR_CLEAR for n in (1, 2, 3))]
    extent_top, extent_bottom = min(roofs), y(1) + unit * .1
    left, card_top, right, card_bottom = avoid
    if left < cx + half and right > cx - half and card_top < extent_bottom and card_bottom > extent_top:
      cx = right + CARD_CLEARANCE + half if (left + right) / 2 <= cx else left - CARD_CLEARANCE - half

  car_z = 1 + bars * GAP_STEP + CAR_CLEAR
  return {
    'cx': cx, 'unit': unit, 'y': y, 'lane': lane, 'car_width': w * 1.7 / car_z, 'car_ground': y(car_z),
    'bars': [(1 + i * GAP_STEP, 1 + i * GAP_STEP + BAR_DEPTH) for i in range(bars)],
  }


def _vector_car(cx, top, w, h, braking, pulse):
  """The drawn car, for when the Civic sprite cannot be loaded."""
  # car seen from behind, lit from above: shadow on the road, tires, cabin with tinted rear glass, mirrors,
  # trunk deck catching the light over a darker rear panel, wrap-around tail lights, plate and bumper
  def at(fx, fy):
    return cx + fx * w, top + fy * h

  def box(x0, y0, x1, y1):
    return [at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)]

  rl.draw_ellipse(int(cx), int(top + h * .99), w * .62, h * .09, _fade(TIRE, 70))
  rl.draw_ellipse(int(cx), int(top + h * .985), w * .54, h * .06, _fade(TIRE, 140))
  for side in (-1, 1):
    _fill(_rounded(box(side * .36 - .105, .70, side * .36 + .105, 1.), w * .045),
          _shade((top + h * .7, rl.Color(58, 62, 74, 255)), (top + h, TIRE)))

  belt = top + h * .45
  _fill(_rounded([at(-.27, 0), at(.27, 0), at(.42, .45), at(-.42, .45)], [w * .11, w * .11, w * .02, w * .02]),
        _shade((top, CAR_LIGHT), (belt, CAR_BODY)))
  _fill(_rounded([at(-.19, .11), at(.19, .11), at(.29, .37), at(-.29, .37)], [w * .05, w * .05, w * .02, w * .02]),
        _shade((top + h * .11, GLASS_TOP), (top + h * .37, CAR_GLASS)))
  _fill([at(-.04, .13), at(.03, .13), at(-.13, .355), at(-.20, .355)], lambda y: _fade(CAR_LIGHT, 40))
  if braking:  # third brake light along the top of the rear glass
    _fill(_rounded(box(-.08, .125, .08, .15), w * .012), lambda y: _mix(TAIL_DIM, LEAD_RED, pulse))
  for side in (-1, 1):
    _fill(_rounded([at(side * .40, .33), at(side * .55, .32), at(side * .55, .41), at(side * .41, .42)][::side], w * .03),
          _shade((top + h * .32, CAR_BODY), (top + h * .42, CAR_SHADE)))

  _fill(_rounded([at(-.44, .43), at(.44, .43), at(.5, .53), at(.49, .76), at(-.49, .76), at(-.5, .53)],
                 [w * .06, w * .06, w * .03, w * .06, w * .06, w * .03]),
        _shade((top + h * .43, CAR_LIGHT), (top + h * .51, CAR_BODY), (top + h * .76, CAR_LOW)))
  # crease where the trunk deck turns down into the rear panel: a bright edge over a soft shadow
  rl.draw_line_ex(rl.Vector2(*at(-.47, .525)), rl.Vector2(*at(.47, .525)), max(1., h * .012), _fade(CAR_LIGHT, 230))
  rl.draw_line_ex(rl.Vector2(*at(-.46, .54)), rl.Vector2(*at(.46, .54)), max(1., h * .014), _fade(CAR_LOW, 150))

  tail = _mix(TAIL_DIM, LEAD_RED, pulse) if braking else TAIL_DIM
  for side in (-1, 1):
    lamp = [at(side * .17, .56), at(side * .495, .55), at(side * .48, .655), at(side * .21, .64)][::side]
    if braking:
      lx, ly = at(side * .33, .60)
      _glow(lx, ly, w * .26, _fade(LEAD_RED, 170 * pulse), _fade(LEAD_RED, 0))
    _fill(_rounded(lamp, w * .025), _shade((top + h * .55, _mix(tail, CAR_LIGHT, .25)), (top + h * .65, _mix(tail, TIRE, .25))))
    if braking:
      _fill(_rounded([at(side * .25, .58), at(side * .44, .575), at(side * .43, .615), at(side * .27, .61)][::side], w * .015),
            lambda y: _fade(rl.Color(255, 196, 186, 255), 230 * pulse))

  _fill(_rounded(box(-.14, .585, .14, .705), w * .02), _shade((top + h * .585, CAR_LOW), (top + h * .705, CAR_SHADE)))
  _fill(_rounded(box(-.115, .605, .115, .69), w * .012), _shade((top + h * .605, CAR_LIGHT), (top + h * .69, CAR_BODY)))

  _fill(_rounded([at(-.49, .72), at(.49, .72), at(.48, .86), at(-.47, .86)], [w * .04, w * .04, w * .07, w * .07]),
        _shade((top + h * .72, CAR_BODY), (top + h * .86, CAR_LOW)))
  rl.draw_line_ex(rl.Vector2(*at(-.47, .725)), rl.Vector2(*at(.47, .725)), max(1., h * .012), _fade(CAR_GLASS, 140))
  _fill(_rounded(box(-.40, .83, .40, .875), w * .02), lambda y: rl.Color(46, 50, 62, 255))


def draw_long_chips(fonts, content, state, long_label, max_text):
  """ICBM MAX chip (only while the speed card, which already shows MAX SET, is hidden), top-left of the view. The
  longitudinal-state label is drawn by draw_long_label above the watermark. Nothing is drawn over a real alert."""
  if not (long_label or max_text) or state.alert.size != AlertSize.NONE:
    return
  x, y = content.x + 24, content.y + 16
  if max_text and card_rect(state) is None:
    fonts.draw('MAX ' + max_text, FontRole.MEDIUM, round(60 * ICBM_SET_SPEED_SCALE), x, y, rl.Color(255, 255, 255, 235))


def draw_long_label(fonts, brand_role, state, long_label, watermark_x, watermark_y, size=30):
  """Longitudinal-state label (Alpha Long / Stock ACC ...) right-aligned to the 'StarPilot' watermark and stacked
  just above it. Nothing is drawn over a real alert. The label uses the brand font (the same role as the
  watermark's right edge). 7.1.0's Sora-800.fnt carries only the ten glyphs of "StarPilot", so the label is set in the
  SemiBold text font; the brand font is used only to measure the watermark it aligns to."""
  if not long_label or state is None or state.alert.size != AlertSize.NONE:
    return
  right = watermark_x + fonts.measure('StarPilot', brand_role, size).width
  width = fonts.measure(long_label, FontRole.SEMI_BOLD, size).width
  draw_halo_text(fonts, long_label, FontRole.SEMI_BOLD, size, right - width, watermark_y - size - 8)


HALO = rl.Color(0, 0, 0, 100)
HALO_OFFSETS = ((-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1))


def draw_halo_text(fonts, text, role, size, x, y, color=rl.Color(255, 255, 255, 235), halo=HALO, radius=1):
  """White text with a dark halo (the text drawn at the 8 neighbours 1 px away underneath) so it stays readable on a bright road or
  sky. The watermark and long label are plain white otherwise and vanish on a bright frame (2026-11-30 renders)."""
  for dx, dy in HALO_OFFSETS:
    fonts.draw(text, role, size, x + dx * radius, y + dy * radius, halo)
  fonts.draw(text, role, size, x, y, color)


LANE_OVERRIDE = rl.Color(0x89, 0x92, 0x8D, 255)  # openpilot's override grey (selfdrive/ui/onroad/augmented_road_view.py:28)
LANE_EDGE = rl.Color(8, 10, 16, 235)
# Honda cluster scheme (Peter's cluster photos, 2026-12-01): LKAS active = solid white dashes, LKAS standby / no lanes =
# hollow white dashes. White like the real lane paint, not green, so the badge reads like the road and the cluster.
LANE_LKAS = rl.Color(240, 242, 245, 255)  # lateral on: filled white dashes
LANE_ACC = rl.Color(190, 195, 204, 255)  # ACC only: hollow white/grey dashes


def _lane_line(cx, side, lane, y, stroke, style, steps=8, phase=0., bend=None, alpha=1.):
  """One lane line as perspective dashes: filled white (lkas), hollow white (acc), filled grey (override), old fade (off).
  `phase` (0..1 of a dash period) slides the dashes toward the viewer, clipped to the road; 0 is the resting layout.
  `bend(z)` is the sideways shift (px) at depth z (None = straight); `alpha` fades the whole line (1 = unchanged)."""
  bend = bend or (lambda z: 0.)
  edge_ink = LANE_EDGE if alpha >= 1. else _fade(LANE_EDGE, LANE_EDGE.a * alpha)
  ink = LANE_OVERRIDE if style == 'override' else LANE_LKAS if style == 'lkas' else LANE_ACC if style == 'acc' else BAR_FILL
  if alpha < 1.:
    ink = _fade(ink, ink.a * alpha)
  step = (ROAD_FAR - 1) / steps
  for i in range(steps):
    z0 = 1 + step * i
    if style == 'off':
      z1 = z0 + step
      rl.draw_line_ex(rl.Vector2(cx + side * lane / z0 + bend(z0), y(z0)), rl.Vector2(cx + side * lane / z1 + bend(z1), y(z1)),
                      max(1., stroke / z0), _fade(BAR_FILL, (200 - 150 * i / steps) * alpha))
  if style == 'off':
    return
  for k in range(-1, steps // 2 + 1):  # a dash every other step; the phase moves them down toward z=1 and the next one in at the far end
    z0, z1 = 1 + step * 2 * (k - phase), 1 + step * (2 * (k - phase) + 1)
    z0, z1 = max(1., z0), min(ROAD_FAR, z1)
    if z0 >= z1:
      continue
    width = 2.9 if style == 'lkas' else 1.6 if style == 'override' else 2.4
    h0, h1 = max(1.5, stroke * width / z0) / 2, max(1.5, stroke * width / z1) / 2
    a, b = cx + side * lane / z0 + bend(z0), cx + side * lane / z1 + bend(z1)
    quad = [(a - h0, y(z0)), (a + h0, y(z0)), (b + h1, y(z1)), (b - h1, y(z1))]
    edge = max(1.5, h0 * .5)
    if style == 'acc':
      for n in range(4):  # the hollow dash is an outline closed on all four sides
        p, q = quad[n], quad[(n + 1) % 4]
        rl.draw_line_ex(rl.Vector2(*p), rl.Vector2(*q), edge * 2.2, edge_ink)
        rl.draw_line_ex(rl.Vector2(*p), rl.Vector2(*q), edge, ink)
    else:  # a filled dash: the dark rim first (half of it shows outside the fill), then one flat fill over it
      for n in range(4):
        rl.draw_line_ex(rl.Vector2(*quad[n]), rl.Vector2(*quad[(n + 1) % 4]), edge * 2.2, edge_ink)
      _fill(quad, ink)


# Silhouette of _vector_car seen from behind, as (fraction of width from centre, fraction of height from roof).
_CAR_HALF = [(.27, 0.), (.40, .33), (.55, .32), (.55, .41), (.44, .43), (.50, .53), (.49, .76), (.465, .76),
             (.465, 1.), (.255, 1.), (.255, .76)]
LEAD_STOPPED_SPEED = .5  # m/s; the lead's own speed (vEgo + vRel) under this counts as stopped
EGO_STOPPED_SPEED = .3  # m/s; ego under this with the lead not moving away counts as both stopped


def lead_stopped(lead) -> bool:
  if lead is None or not all(math.isfinite(v) for v in (lead.v_ego, lead.v_rel)):
    return False
  # stopped behind it counts too: at our standstill vRel is the lead's speed, but a jittery vRel must not unlight it
  return lead.v_ego + lead.v_rel < LEAD_STOPPED_SPEED or (lead.v_ego < EGO_STOPPED_SPEED and abs(lead.v_rel) < 1.)


CAR_OUTLINE = _CAR_HALF + [(-fx, fy) for fx, fy in reversed(_CAR_HALF)]


ROAD_BEND_CURV = .01        # 1/m at which the far end of the road has shifted ROAD_BEND_MAX lane widths
ROAD_BEND_MAX = .6          # cap on the far-end shift, in lane widths, so the road never leaves the badge
ROAD_PROB_FULL = .6         # a lane line at or above this confidence is drawn at full strength
ROAD_PROB_MIN_ALPHA = .25   # ...and at probability 0 it is still drawn this strongly
ROAD_LOOKAHEAD = 40.        # m: where the model's path is read to get its curvature
ROAD_CURV_CLAMP = .02       # 1/m
ROAD_CURV_TAU = .3          # s: low-pass on the curvature
_road_state = {'curv': 0., 'last': None}


@dataclass(frozen=True)
class RoadView:
  """How openpilot sees the road: path curvature (1/m, + = left) and the confidence of the left / right lane lines (0..1)."""
  curvature: float
  left_prob: float
  right_prob: float


def road_bend(road, lane):
  """bend(z): sideways shift in px of the road centreline at depth z (1 = near edge, ROAD_FAR = horizon). Quadratic in the
  distance walked, so the near end stays put and the far end swings: left curve (+curvature) shifts left (negative x)."""
  if road is None:
    return lambda z: 0.
  frac = max(-1., min(1., road.curvature / ROAD_BEND_CURV)) * ROAD_BEND_MAX
  return lambda z: -frac * lane * ((z - 1.) / (ROAD_FAR - 1.)) ** 2


def road_line_alpha(prob):
  """Strength of a lane line from its probability: ROAD_PROB_MIN_ALPHA at 0, full from ROAD_PROB_FULL up."""
  p = max(0., min(1., prob / ROAD_PROB_FULL))
  return ROAD_PROB_MIN_ALPHA + (1. - ROAD_PROB_MIN_ALPHA) * p


def road_view_from_model(sm, now):
  """RoadView from sm['modelV2'] (curvature from the model path ~ROAD_LOOKAHEAD m ahead, low-passed; lane line probs 1 and 2),
  or None on anything missing or invalid. Never raises."""
  try:
    msg = sm['modelV2']
    xs, ys = [float(v) for v in msg.position.x], [float(v) for v in msg.position.y]
    probs = [float(v) for v in msg.laneLineProbs]
    if len(xs) < 2 or len(xs) != len(ys) or len(probs) < 3 or not all(math.isfinite(v) for v in (*xs, *ys, *probs[1:3])):
      return None
    if any(b <= a for a, b in zip(xs, xs[1:], strict=False)) or xs[0] > ROAD_LOOKAHEAD * .5:
      return None
    x = min(ROAD_LOOKAHEAD, xs[-1])
    i = max(1, next((k for k, v in enumerate(xs) if v >= x), len(xs) - 1))
    t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    lateral = ys[i - 1] + (ys[i] - ys[i - 1]) * t
    curv = max(-ROAD_CURV_CLAMP, min(ROAD_CURV_CLAMP, 2. * lateral / (x * x)))
    st = _road_state
    last, st['last'] = st['last'], now
    if last is None or not 0. <= now - last <= 1.:
      st['curv'] = curv
    else:
      st['curv'] += (curv - st['curv']) * (1. - math.exp(-(now - last) / ROAD_CURV_TAU))
    clip = lambda p: max(0., min(1., p))
    return RoadView(st['curv'], clip(probs[1]), clip(probs[2]))
  except Exception:
    return None


def lead_badge(fonts, content, present, lead=None, trend=None, now=None, personality=None, avoid=None, anchor=None,
               lane_state='off', cue=None, lead_speed=None, road=None):
  """Lead car on the following-distance bars, like the Honda cluster: the Civic sits closer at 1 bar and further away
  at 3. A soft halo carries the state: yellow while the lead holds speed, red with its brake lamps lit while it brakes
  (pulsing when it brakes hard), teal while it pulls away. `cue` outlines the car itself: 'stopping' red, 'slowing' yellow.
  `lead_speed` (m/s, None = still) rolls the car's tyres: tread scrolls with the lead's speed and stops when it does.
  `road` (RoadView, None = straight road) bends the lane lines and bars with the model's curvature and fades each line with
  its confidence; the lead car sits on the far end of that path."""
  state = trend or STEADY if present else STEADY
  braking = state == BRAKING
  accent = LEAD_RED if braking or (present and cue == STOPPING) else LEAD_TEAL if state == PULLING_AWAY else LEAD_YELLOW
  now = time.monotonic() if now is None else now
  hard = braking and lead is not None and lead.a_lead <= -2.5
  pulse = .5 + .5 * math.sin(now / .45 * 2 * math.pi) if hard else 1.
  # brake lamps also stay lit while the lead is stopped, like a real car held on its brakes (Peter, 2026-12-01)
  lamps = braking or lead_stopped(lead) if present else False

  phase = tire_phase(lead_speed if present else None, now)  # one roll phase drives the tyres and the lane dashes
  g = badge_geometry(content, personality, avoid, anchor)
  cx, y, lane = g['cx'], g['y'], g['lane']
  car_w, ground = g['car_width'], g['car_ground']
  bend, probs = road_bend(road, lane), (1., 1.) if road is None else (road.left_prob, road.right_prob)
  car_z = 1 + len(g['bars']) * GAP_STEP + CAR_CLEAR
  cx += bend(car_z)  # the lead sits on the far end of the (bent) road
  car_h = car_w * .875  # roof to tyres

  if present:
    _glow(cx, ground - car_h * .45, car_w * .95, _fade(accent, 85 * pulse), _fade(accent, 0))

  # lane lines from the near edge into the distance; their look carries the lateral / ACC-only / override state
  stroke = max(1.5, g['unit'] * .085)
  for side, prob in zip((-1, 1), probs, strict=True):
    if road is None:
      _lane_line(cx, side, lane, y, stroke, lane_state, phase=phase)
    else:
      _lane_line(cx, side, lane, y, stroke, lane_state, phase=phase, bend=bend, alpha=road_line_alpha(prob))

  # one bar per distance step, drawn on the road in perspective
  for near, far in g['bars']:
    half_near, half_far = lane * .8 / near, lane * .8 / far
    bn, bf = bend(near), bend(far)
    _fill([(cx - half_far + bf, y(far)), (cx + half_far + bf, y(far)), (cx + half_near + bn, y(near)), (cx - half_near + bn, y(near))],
          BAR_FILL)

  if not present:  # no lead: the car is an outline, traced from the drawn car's cabin, mirrors, body and tires
    top, h = ground - car_w * .74, car_w * .74
    pts = _rounded([(cx + fx * car_w, top + fy * h) for fx, fy in CAR_OUTLINE],
                   [car_w * (.08 if fy == 0 else .015) for _, fy in CAR_OUTLINE])
    for p, q in zip(pts, pts[1:] + pts[:1], strict=True):
      rl.draw_line_ex(rl.Vector2(*p), rl.Vector2(*q), max(2., car_w * .035), _fade(BAR_FILL, 220))
    return
  sprite_w = round(car_w / SPRITE_CAR_WIDTH)
  sprite = lead_sprite(fonts, LEAD_SPRITE, sprite_w)
  if sprite is None:
    _vector_car(cx, ground - car_w * .74, car_w, car_w * .74, lamps, pulse)
    return
  x0, y0 = round(cx - sprite.width / 2), round(ground - sprite.height * SPRITE_GROUND)
  source = rl.Rectangle(0, 0, sprite.width, sprite.height)
  dest = rl.Rectangle(x0, y0, sprite.width, sprite.height)
  # in a curve the car is squeezed about its tyre-contact centre to suggest yaw (upright, never rotated); None when straight
  t = road_turn(bend, y, car_z) if road is not None else 0.
  turn = (x0 + sprite.width / 2, y0 + sprite.height * SPRITE_GROUND, t) if t else None
  layers = _cue_outline(fonts, sprite_w, x0, y0, cue, now, turn)
  car_dest, origin, rot = _turned(dest, turn)
  rl.draw_texture_pro(sprite, source, car_dest, origin, rot, SPRITE_TINT)
  _cue_lamps(layers, x0, y0, sprite.width, sprite.height, car_w, turn)
  if lamps:
    lit = lead_sprite(fonts, LEAD_SPRITE_BRAKE, sprite_w)
    if lit is not None:
      rl.draw_texture_pro(lit, source, car_dest, origin, rot, _fade(SPRITE_TINT, 255 * pulse))
  _draw_tires(car_dest.x, y0, car_dest.width, sprite.height, phase)
  if lamps:
    for fx, fy in SPRITE_LAMPS:
      _glow(*_turn_point(x0 + sprite.width * fx, y0 + sprite.height * fy, turn), car_w * .2, _fade(LEAD_RED, 120 * pulse), _fade(LEAD_RED, 0))


def lead_speed_of(lead):
  """The lead's own speed in m/s for the tyre roll: the XCP radar speed when there is one, else vEgo + vRel. None = unknown."""
  if lead is None:
    return None
  v = lead.v_lead_xcp if math.isfinite(lead.v_lead_xcp) else lead.v_ego + lead.v_rel
  return max(0., v) if math.isfinite(v) else None


def tire_phase(speed, now):
  """Tread phase in stripe periods, advanced by speed * dt (rate capped at TIRE_MAX_PASSES), so it only ever grows smoothly:
  a speed change changes the slope, never the value. Frozen at zero speed; speed None resets the clock (no animation)."""
  st = _tire_state
  last, st['last'] = st['last'], (now if speed is not None else None)
  if speed is None or not math.isfinite(speed) or last is None or now < last:
    return st['phase']
  rate = min(max(speed, 0.) * TIRE_PASSES_PER_M, TIRE_MAX_PASSES)
  st['phase'] = (st['phase'] + rate * min(now - last, TIRE_MAX_DT)) % 1.
  return st['phase']


def _draw_tires(x0, y0, w, h, phase):
  """Low-contrast tread stripes scrolling down each tyre block, clipped to it: one dark and one light band per period."""
  for fx0, fy0, fx1, fy1 in SPRITE_TIRES:
    rx, ry, rw, rh = x0 + w * fx0, y0 + h * fy0, w * (fx1 - fx0), h * (fy1 - fy0)
    period = rh / TIRE_STRIPES
    rl.begin_scissor_mode(int(rx), int(ry), max(1, round(rw)), max(1, round(rh)))
    for i in range(-1, TIRE_STRIPES + 1):
      y = ry + (i + phase) * period
      rl.draw_rectangle_rec(rl.Rectangle(rx, y, rw, period * .45), TIRE_DARK)
      rl.draw_rectangle_rec(rl.Rectangle(rx, y + period * .5, rw, period * .2), TIRE_LIGHT)
    rl.end_scissor_mode()


def cue_pulse(cue, now):
  """Glow brightness of a cue at `now` (monotonic seconds): a sine easing between its trough and 1."""
  hz, low = CUE_PULSE[cue]
  return low + (1. - low) * (.5 + .5 * math.sin(now * hz * 2 * math.pi))


def cue_layers(cue, now):
  """[(cue, fade level 0..1, pulse 0..1)] to draw this frame. Each cue's level eases toward 1 while it is the active
  cue and toward 0 otherwise, over CUE_FADE, so a cue fades in and out and cross-fades into the other one. Empty (and
  no work beyond a dict update) while nothing is showing."""
  st = _cue_state
  last, st['last'] = st['last'], now
  dt = 0. if last is None or now < last else now - last
  levels = st['levels']
  for name in levels:
    if dt > 1.:  # not drawn for a while: snap rather than animate stale state
      levels[name] = 1. if name == cue else 0.
    else:
      levels[name] = min(1., levels[name] + dt / CUE_FADE) if name == cue else max(0., levels[name] - dt / CUE_FADE)
  return [(name, lvl, cue_pulse(name, now)) for name, lvl in levels.items() if lvl > 0.]


ROAD_TURN_MAX = 12.  # degrees: most the lead car is turned to follow the road


def road_turn_angle(bend, y, z):
  """Screen angle in degrees (raylib: clockwise positive, so a left curve is negative) of the road centreline at depth z, from
  the slope of bend(z) against the screen height y(z). Capped at ROAD_TURN_MAX; exactly 0. for a straight road."""
  dz = .05
  dx, dy = bend(z + dz) - bend(z - dz), y(z + dz) - y(z - dz)
  if dx == 0. or dy == 0.:
    return 0.
  return max(-ROAD_TURN_MAX, min(ROAD_TURN_MAX, math.degrees(math.atan2(dx, -dy if dy < 0 else dy))))


ROAD_YAW_SQUASH = .12  # most the car is narrowed (x .88) at full turn


def road_turn(bend, y, z):
  """Signed turn amount -1..1 (left curve negative): the road slope at depth z over ROAD_TURN_MAX; exactly 0. when straight."""
  return road_turn_angle(bend, y, z) / ROAD_TURN_MAX


def _squash(turn):
  return 1. if turn is None else 1. - ROAD_YAW_SQUASH * abs(turn[2])


def _turn_point(x, y, turn):
  """(x, y) squeezed horizontally about the pivot turn = (pivot_x, pivot_y, t); unchanged when turn is None."""
  return (x, y) if turn is None else (turn[0] + (x - turn[0]) * _squash(turn), y)


def _turned(dest, turn):
  """(dest, origin, rotation) for rl.draw_texture_pro: dest narrowed about the pivot to suggest yaw while the car stays
  upright (rotation is always 0, a rotated rear view reads as roll). Untouched when turn is None."""
  if turn is None:
    return dest, rl.Vector2(0, 0), 0.
  sq = _squash(turn)
  return rl.Rectangle(turn[0] - (turn[0] - dest.x) * sq, dest.y, dest.width * sq, dest.height), rl.Vector2(0, 0), 0.


def _cue_outline(fonts, sprite_w, x0, y0, cue, now=None, turn=None):
  """Silhouette outline of the lead car itself, drawn behind it: red while the planner is stopping, yellow while it is
  slowing, none otherwise. The solid stroke stays put; the glow breathes (slowing ~1.2 Hz, stopping ~2 Hz), and a cue
  fades in, out and cross-fades over CUE_FADE. Only cached textures are tinted, no per-frame image work.
  Returns the active layers, [(cue, level, pulse)], for the tail-lamp emphasis."""
  layers = cue_layers(cue, time.monotonic() if now is None else now)
  if not layers:
    return layers
  built = lead_silhouette(fonts, LEAD_SPRITE, sprite_w)
  if built is None:
    return []
  glow, pad, stroke = built
  src, dest = rl.Rectangle(0, 0, glow.width, glow.height), rl.Rectangle(x0 - pad, y0 - pad, glow.width, glow.height)
  dest, origin, rot = _turned(dest, turn)
  for name, level, pulse in layers:
    rl.draw_texture_pro(glow, src, dest, origin, rot, _fade(CUE_COLORS[name], 235 * level * pulse))
  for name, level, _ in layers:
    rl.draw_texture_pro(stroke, src, dest, origin, rot, _fade(CUE_COLORS[name], 235 * level))
  return layers


def _cue_lamps(layers, x0, y0, sprite_w, sprite_h, car_w, turn=None):
  """While stopping, a soft red glow over each tail lamp, pulsing with the outline."""
  for name, level, pulse in layers:
    if name == STOPPING:
      for fx, fy in SPRITE_LAMPS:
        _glow(*_turn_point(x0 + sprite_w * fx, y0 + sprite_h * fy, turn), car_w * .22, _fade(LEAD_RED, CUE_LAMP_ALPHA * level * pulse), _fade(LEAD_RED, 0))
