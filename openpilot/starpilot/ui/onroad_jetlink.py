"""Big model card for native and Android Auto screens."""
import re
import time
from typing import NamedTuple

from openpilot.starpilot.ui.raylib import rl

from openpilot.starpilot.models.catalog import BUNDLED_CURRENT, model_entries
from openpilot.starpilot.models.jetlink_status import JetlinkStatus
from openpilot.starpilot.models.receipt import process_start_ticks, read_pair_receipt, read_receipt
from openpilot.starpilot.models.status import LaboratoryLoad, ModelLoad, ModelVariant
from openpilot.starpilot.ui import clip
from openpilot.starpilot.ui.models_state import model_display_text
from openpilot.starpilot.ui.onroad_customization import JETLINK_SIZE, JETLINK_WIDGET, offset as widget_offset, widget_size
from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadState, slc_action_occludes, speed_limit_bounds
from openpilot.starpilot.ui.presentation import FontRole, Profile
from openpilot.starpilot.ui.settings_geometry import elide_text

GREEN = rl.Color(70, 200, 110, 255)
ORANGE = rl.Color(255, 150, 60, 255)
ACCENT = rl.Color(199, 174, 247, 255)
GRAY = rl.Color(140, 136, 152, 255)
TEXT = rl.Color(245, 242, 252, 255)
MUTED = rl.Color(214, 210, 224, 255)
BIG, SMALL = 'Big model', 'Small model'
# 20 Hz frames: a host this close to 50 ms is about to fall behind
SLOW_MS = 40.
SCROLL_SPEED = 40
SCROLL_GAP = 60
SCROLL_PAUSE = 2.0
MODEL_TTL = 1.0
_PR_PREFIX = re.compile(r'^#[0-9]+(?:\s+|$)')
_TRAILING_DATE = re.compile(r' \([A-Za-z]+ \d{1,2}, \d{4}\)$')
ABBREVIATIONS = (
  ('Regret Driven Framework', 'RDF'),
  ('Terrific Super Fantastic', 'TSF'),
  ('Vegetarian-Filet-O-Fish', 'V-Filet-O-Fish'),
)
JETLINK_DETAIL = {'ready': ('Jetlink ready', ACCENT), 'connecting': ('Jetlink connecting', ACCENT),
                  'connected': ('Jetlink connected', ACCENT), 'disconnected': ('Jetlink offline', GRAY),
                  'unavailable': ('Jetlink error', ORANGE)}
CHESTNUT_DETAIL = {'loading': ('Chestnut loading', ACCENT), 'ready': ('Chestnut ready', ACCENT),
                   'uncompiled': ('Chestnut not built', ACCENT)}

_model_cache: tuple[float, tuple[str, str]] | None = None


def abbreviate_model_name(name: str) -> str:
  """Normalize and shorten catalog/Jetlink model names for the ASCII bitmap atlas and 420px card."""
  if '/' in name:
    return ' / '.join(part for p in name.split('/') if (part := abbreviate_model_name(p)))
  text = _PR_PREFIX.sub('', model_display_text(name))
  text = _TRAILING_DATE.sub('', text)
  for old in ('•', '·', '—', '–'):
    text = text.replace(old, '-')
  if text.endswith(' Model'):
    text = text[:-6].rstrip()
  for full, short in ABBREVIATIONS:
    text = text.replace(full, short)
  return text.strip()


def scroll_offset(text_width: float, width: float, seconds: float) -> float:
  """Pause, then scroll long text until its repeat reaches the start."""
  if text_width <= width:
    return 0.0
  travel = text_width + SCROLL_GAP
  elapsed = max(0.0, seconds)
  return min(travel, max(0.0, elapsed % (SCROLL_PAUSE + travel / SCROLL_SPEED) - SCROLL_PAUSE) * SCROLL_SPEED)


def _entry_name(entries: dict, model_id: str, variant: ModelVariant | None = None) -> str:
  if not model_id:
    return ''
  if model_id == BUNDLED_CURRENT and variant is ModelVariant.CHESTNUT:
    return ''
  entry = entries.get(model_id)
  return entry.name if entry is not None else model_id


def _live_load(load: ModelLoad | LaboratoryLoad | None) -> bool:
  return (load is not None and load.process_start_ticks > 0 and process_start_ticks(load.pid) == load.process_start_ticks and
          0 < load.loaded_mono_ns <= time.monotonic_ns())


def _read_model_names() -> tuple[str, str]:
  entries = model_entries()
  pair = read_pair_receipt()
  if pair is not None and _live_load(pair):
    names = (abbreviate_model_name(_entry_name(entries, mid)) for mid in (pair.lateral_id, pair.longitudinal_id))
    name = ' / '.join(part for part in names if part)
    return name, name
  load = read_receipt()
  if load is not None and _live_load(load):
    name = abbreviate_model_name(_entry_name(entries, load.model_id, load.variant))
    return ('', name) if load.variant is ModelVariant.CHESTNUT else (name, '')
  return '', ''


def local_model_names(now: float | None = None) -> tuple[str, str]:
  """Cached (small, big) names from receipts belonging to a live modeld process."""
  global _model_cache
  ts = time.monotonic() if now is None else now
  if _model_cache is not None and 0 <= ts - _model_cache[0] < MODEL_TTL:
    return _model_cache[1]
  try:
    result = _read_model_names()
  except Exception:
    result = ('', '')
  _model_cache = (ts, result)
  return result


class Card(NamedTuple):
  title: str
  detail: str
  dot: rl.Color
  latency_ms: float | None = None

  @property
  def tier(self) -> str:
    is_green = self.dot is GREEN or (self.dot.r, self.dot.g, self.dot.b) == (GREEN.r, GREEN.g, GREEN.b)
    return 'BIG' if is_green and self.detail in ('Jetlink', 'Chestnut') else 'SMALL'


def big_model_card(jetlink: JetlinkStatus, gpu: str | None = None, chestnut: bool = False,
                   *, small: str = '', big: str = '') -> Card:
  """`gpu` is UIState.chestnut_state's value or None; `chestnut` is whether one is fitted."""
  small_name = abbreviate_model_name(small) or SMALL
  jetlink_big = abbreviate_model_name(jetlink.model or big) or BIG
  chestnut_big = abbreviate_model_name(big) or BIG
  if jetlink.state != 'off':
    if jetlink.state == 'active':
      return Card(jetlink_big, 'Jetlink', GREEN, jetlink.latency_ms)
    if jetlink.offer:
      return Card(small_name, 'Re-engage to switch', ORANGE if gpu == 'failed' else ACCENT)
    if gpu == 'failed' and jetlink.state not in ('disconnected', 'unavailable'):
      return Card(small_name, 'Fell back', ORANGE)
    if jetlink.state == 'connected' and jetlink.building:
      return Card(small_name, 'Jetlink building', ACCENT)
    return Card(small_name, *JETLINK_DETAIL.get(jetlink.state, JETLINK_DETAIL['unavailable']))
  if not chestnut:
    return Card(small_name, '', GREEN)
  if gpu == 'active':
    return Card(chestnut_big, 'Chestnut', GREEN)
  if gpu == 'failed':
    return Card(small_name, 'Fell back', ORANGE)
  return Card(small_name, *CHESTNUT_DETAIL.get(gpu, ('Chestnut', ACCENT)))


def gpu_inputs(ui) -> tuple[str | None, bool]:
  """(UIState.chestnut_state's value, a Chestnut is fitted) for big_model_card."""
  if getattr(ui, 'projection_read_only', False):
    ui._update_chestnut_state()
  return ui.chestnut_state.value, bool(ui.sm["deviceState"].chestnutPresent)


class JetlinkStatusWidget:
  def __init__(self, fonts, ticks=time.monotonic, models=local_model_names):
    self.fonts = fonts
    self.ticks = ticks
    self.models = models
    self.status = JetlinkStatus()
    self.gpu: str | None = None
    self.chestnut = False
    self.small = ''
    self.big = ''
    self._scroll: tuple[str, float] | None = None

  def _fit(self, text, role, size, width):
    measured = self.fonts.measure(text, role, size)
    return size * width / measured.width if measured.width > width else size

  def render(self, state):
    placed = state.customization['layouts']['large'].get(JETLINK_WIDGET)
    if not placed or not placed['enabled'] or state.alert.size != 'none':
      return
    small, big = (self.small, self.big) if (self.small or self.big) else self.models()
    card = big_model_card(self.status, self.gpu, self.chestnut, small=small, big=big)
    rect = rl.Rectangle(placed['x'], placed['y'], *JETLINK_SIZE)
    rl.draw_rectangle_rounded(rect, 1.0, 16, rl.Color(15, 13, 23, round(235 * placed.get('opacity', 85) / 100)))
    rl.draw_circle_v(rl.Vector2(rect.x + 40, rect.y + 30), 7.5, card.dot)
    right = rect.x + rect.width - 32
    if card.latency_ms is not None:
      value, unit = f'{card.latency_ms:.1f}', 'ms'
      unit_w = self.fonts.measure(unit, FontRole.NORMAL, 18).width
      value_w = self.fonts.measure(value, FontRole.SEMI_BOLD, 24).width
      self.fonts.draw(unit, FontRole.NORMAL, 18, right - unit_w, rect.y + 18, MUTED)
      right -= unit_w + 6
      self.fonts.draw(value, FontRole.SEMI_BOLD, 24, right - value_w, rect.y + 13,
                      ORANGE if card.latency_ms >= SLOW_MS else TEXT)
      right -= value_w + 12
    tier_x = rect.x + 58
    if not card.detail:
      self.fonts.draw('DRIVING MODEL', FontRole.SEMI_BOLD, 20, tier_x, rect.y + 17, MUTED)
    else:
      tier = card.tier
      tier_w = self.fonts.measure(tier, FontRole.SEMI_BOLD, 20).width
      self.fonts.draw(tier, FontRole.SEMI_BOLD, 20, tier_x, rect.y + 17, MUTED)
      dot_x = tier_x + tier_w + 10
      rl.draw_circle_v(rl.Vector2(dot_x, rect.y + 30), 2.8, MUTED)
      detail_x = dot_x + 10
      detail = card.detail.upper()
      detail_size = self._fit(detail, FontRole.SEMI_BOLD, 20, max(40, right - detail_x))
      self.fonts.draw(detail, FontRole.SEMI_BOLD, detail_size, detail_x, rect.y + 17, MUTED)
    left = rect.x + 32
    width = rect.width - 64
    title_w = self.fonts.measure(card.title, FontRole.SEMI_BOLD, 28).width
    if title_w <= width:
      self._scroll = None
      self.fonts.draw(card.title, FontRole.SEMI_BOLD, 28, left, rect.y + 47, TEXT)
      return
    now = self.ticks()
    if self._scroll is None or self._scroll[0] != card.title:
      self._scroll = (card.title, now)
    offset = scroll_offset(title_w, width, now - self._scroll[1])
    clip.begin_scissor_mode(left, rect.y + 45, width, 44)
    try:
      for start in (left - offset, left - offset + title_w + SCROLL_GAP):
        if start < left + width:
          self.fonts.draw(card.title, FontRole.SEMI_BOLD, 28, start, rect.y + 47, TEXT)
    finally:
      clip.end_scissor_mode()


COMPACT_MODEL_HEIGHT = 28
COMPACT_MODEL_ROWS = (12, 48)
COMPACT_LINK_WIDTH = 80
COMPACT_LINK_HALF_GAP = 3
COMPACT_LINK_Y = Profile.COMPACT.size[1] - 12 - COMPACT_MODEL_HEIGHT
COMPACT_MODEL_MAX_WIDTH = 160
COMPACT_MODEL_CENTER = 233  # midway between the set speed (ends at 152) and speed limit (starts at 314)
COMPACT_TIER_SIZE = 14
COMPACT_BACKGROUND = rl.Color(15, 13, 23, 220)


def _compact_model_fits(state: OnroadState, x: int, y: int, width: float, *, torque_top: float | None = None) -> bool:
  right, bottom = x + width, y + COMPACT_MODEL_HEIGHT
  if slc_action_occludes(Profile.COMPACT, state, (x, y, right, bottom)):
    return False
  for key, pos in state.customization['layouts']['compact'].items():
    if not pos['enabled'] or pos['x'] >= right or pos['y'] >= bottom:
      continue
    # A hidden sign occupies no space. Honor a user-moved sign's reserved area.
    if (key == 'speed_limit' and widget_offset(state.customization, Profile.COMPACT, key) == (0, 0) and
        speed_limit_bounds(Profile.COMPACT, state) is None):
      continue
    if key == 'torque_bar' and (not state.lateral_active or not state.torque_source_available or
                               (torque_top is not None and torque_top >= bottom)):
      continue
    if ((key == 'rear_fog' and not state.ford_rear_fog_on) or
        (key in ('nav_card', 'nav_chip') and state.navigation is None) or
        key == 'pip_left' or  # Full-frame side camera. The caller yields when it is visible.
        (key == 'stopped_timer' and state.stopped_duration_s is None)):
      continue
    w, h = widget_size(state.customization, Profile.COMPACT, key)
    if pos['x'] + w > x and pos['y'] + h > y:
      return False
  return True


def _compact_link_icons(link: JetlinkStatus, big: bool, x: int, y: int) -> None:
  from openpilot.system.ui.lib.application import gui_app

  # The USB host can be up while the local model still drives. Never show a
  # green GPU from the slower Jetlink feed alone, including during fallback.
  if link.state == 'active' and big:
    gpu = GREEN
  elif link.state in ('active', 'unavailable'):
    gpu = ORANGE
  elif link.state == 'disconnected':
    gpu = GRAY
  else:
    gpu = ACCENT
  usb = GREEN if link.port == 'connected' else ACCENT if link.port == 'device' else GRAY
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, COMPACT_LINK_WIDTH, COMPACT_MODEL_HEIGHT), 0.7, 8, COMPACT_BACKGROUND)
  # Align the inner edges around the dot even when the texture widths differ.
  center = x + COMPACT_LINK_WIDTH // 2
  gpu_icon = gui_app.texture('icons_mici/chestnut.png', 27, 20)
  usb_icon = gui_app.texture('icons_mici/usb.png', 31, 20)
  rl.draw_texture_ex(gpu_icon, rl.Vector2(center - COMPACT_LINK_HALF_GAP - gpu_icon.width, y + 4), 0, 1, gpu)
  rl.draw_texture_ex(usb_icon, rl.Vector2(center + COMPACT_LINK_HALF_GAP, y + 4), 0, 1, usb)


def render_compact_model(fonts, state: OnroadState, *, torque_top: float | None = None) -> None:
  """Keep the name at the top and align the Jetlink icons with the torque dot on comma 4."""
  if state.alert.size != AlertSize.NONE or state.reversing or state.quick_select_open or state.slc_prompt_open:
    return
  if state.jetlink is not None and state.customization.get('showJetlinkIcons', True):
    # The saved torque footprint reserves the maximum arc. Use the current edge
    # so the icons can stay low when steering demand is small.
    bar = state.customization['layouts']['compact']['torque_bar']
    bar_width, bar_height = widget_size(state.customization, Profile.COMPACT, 'torque_bar')
    x = int(bar['x'] + bar_width / 2) - COMPACT_LINK_WIDTH // 2
    y = COMPACT_LINK_Y
    if bar['enabled'] and state.lateral_active and state.torque_source_available:
      top = torque_top if torque_top is not None else bar['y']
      if bar['y'] + bar_height > y:
        y = min(y, int(top) - COMPACT_MODEL_HEIGHT - 4)
    if y >= 120 and _compact_model_fits(state, x, y, COMPACT_LINK_WIDTH, torque_top=torque_top):
      _compact_link_icons(state.jetlink, state.running_model is not None and state.running_model[0], x, y)
  if state.running_model is None or not state.customization.get('showDrivingModelName', True):
    return
  big, name = state.running_model
  tier = 'BIG' if big else 'SMALL'
  role = FontRole.SEMI_BOLD
  tier_width = fonts.measure(tier, role, COMPACT_TIER_SIZE).width
  name = abbreviate_model_name(name)
  name_width = COMPACT_MODEL_MAX_WIDTH - tier_width - 20
  size = 16
  while name and size > 13 and fonts.measure(name, role, size).width > name_width:
    size -= 1
  name = elide_text(fonts, name, role, size, name_width) if name else ''
  width = tier_width + 14 + (6 + fonts.measure(name, role, size).width if name else 0)
  x = round(COMPACT_MODEL_CENTER - width / 2)
  height = COMPACT_MODEL_HEIGHT
  for y in COMPACT_MODEL_ROWS:
    if _compact_model_fits(state, x, y, width):
      break
  else:
    return
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), 0.7, 8, COMPACT_BACKGROUND)
  for text, left, font_size, tint in ((tier, x + 7, COMPACT_TIER_SIZE, GREEN if big else ACCENT), (name, x + 13 + tier_width, size, TEXT)):
    if text:
      top, bottom = fonts.vertical_ink(text, role, font_size)
      fonts.draw(text, role, font_size, left, round(y + (height - top - bottom) / 2), tint)
