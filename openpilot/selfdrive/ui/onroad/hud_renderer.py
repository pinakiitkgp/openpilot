from openpilot.starpilot.ui.raylib import rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.onroad.exp_button import ExpButton
from openpilot.selfdrive.ui.onroad.model_source import ModelSource
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight, FONT_SCALE
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  border_size: int = 30
  button_size: int = 192
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204
  wheel_icon_size: int = 144


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 40
  set_speed: int = 90


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  DISENGAGED = rl.Color(145, 155, 149, 255)
  OVERRIDE = rl.Color(145, 155, 149, 255)  # Added
  ENGAGED = rl.Color(128, 216, 166, 255)
  DISENGAGED_BG = rl.Color(0, 0, 0, 153)
  OVERRIDE_BG = rl.Color(145, 155, 149, 204)
  ENGAGED_BG = rl.Color(128, 216, 166, 204)
  GREY = rl.Color(166, 166, 166, 255)
  DARK_GREY = rl.Color(114, 114, 114, 255)
  BLACK_TRANSLUCENT = rl.Color(0, 0, 0, 166)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  BORDER_TRANSLUCENT = rl.Color(255, 255, 255, 75)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK


UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()


_SOURCE_CHIP_COLORS = {
  "fusion": rl.Color(150, 70, 230, 255),
  "radar": rl.Color(40, 110, 255, 255),
  "vision": rl.Color(255, 40, 40, 255),
}
_SOURCE_CHIP_NEUTRAL = rl.Color(110, 116, 124, 255)
_ink_cache: dict[tuple, tuple[float, float, float, float]] = {}


def source_chip_color(kind: str) -> rl.Color:
  """Chip colour for a source: fusion purple, radar blue, vision red (the road-dot colours), anything else neutral grey."""
  return _SOURCE_CHIP_COLORS.get(str(kind).lower(), _SOURCE_CHIP_NEUTRAL)


def _text_scale(font_scale: float | None) -> float:
  """Pixel scale applied to a nominal size: the app wraps draw_text_ex with FONT_SCALE; without that wrapper it is 1."""
  if font_scale is not None:
    return font_scale
  return FONT_SCALE if hasattr(rl, "_orig_draw_text_ex") else 1.0


def label_ink_box(font: rl.Font, text: str, px: float, spacing: float) -> tuple[float, float, float, float]:
  """(ink_left, ink_width, cap_top, cap_height) of a run drawn at pixel size px, relative to its draw position.
  Horizontal: first glyph's left bearing to the last glyph's right ink edge (drops the trailing letter spacing and side bearings).
  Vertical: the uppercase 'H' ink box, not the font's line box, so capitals centre optically."""
  key = (id(font), font.texture.id, text, round(px, 3), round(spacing, 4))
  hit = _ink_cache.get(key)
  if hit is not None:
    return hit
  k = px / font.baseSize
  x, left, right = 0.0, None, 0.0
  for ch in text:
    i = rl.get_glyph_index(font, ord(ch))
    glyph, rec = font.glyphs[i], font.recs[i]
    if not ch.isspace() and rec.width > 0:
      if left is None:
        left = x + glyph.offsetX * k
      right = x + (glyph.offsetX + rec.width) * k
    x += (glyph.advanceX or rec.width) * k + spacing
  h = rl.get_glyph_index(font, ord("H"))
  cap_top, cap_h = font.glyphs[h].offsetY * k, font.recs[h].height * k
  result = (left or 0.0, max(right - (left or 0.0), 0.0), cap_top, cap_h)
  if len(_ink_cache) > 512:
    _ink_cache.clear()
  _ink_cache[key] = result
  return result


def draw_centered_label(font: rl.Font, text: str, rect: rl.Rectangle, size: float, spacing: float, color: rl.Color,
                        font_scale: float | None = None) -> None:
  """Draw text so its ink box (width) and capital height are centred in rect, whatever the font's bearings and line box."""
  k = _text_scale(font_scale)
  px = size * k
  left, ink_w, cap_top, cap_h = label_ink_box(font, text, px, spacing)
  pos = rl.Vector2(rect.x + (rect.width - ink_w) / 2 - left, rect.y + (rect.height - cap_h) / 2 - cap_top)
  getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)(font, text, pos, px, spacing, color)


def source_chip_size(font_bold: rl.Font, label: str, scale: float = 1.0, font_scale: float | None = None) -> tuple[float, float]:
  """(width, height) of a source chip: ink width plus equal padding on both sides."""
  size, spacing, pad = round(28 * scale), 3.5 * scale, 18.0 * scale
  return label_ink_box(font_bold, label, size * _text_scale(font_scale), spacing)[1] + 2 * pad, 54.0 * scale


def draw_source_chip(font_bold: rl.Font, label: str, rect_or_xy, scale: float, color: rl.Color,
                     font_scale: float | None = None) -> rl.Rectangle:
  """The pill's coloured source chip with a bold, letter-spaced, ink-centred white label. rect_or_xy is the chip rectangle or
  (left, vertical_centre), in which case the chip is sized to its label. Returns the chip rectangle."""
  if isinstance(rect_or_xy, rl.Rectangle):
    rect = rect_or_xy
  else:
    w, h = source_chip_size(font_bold, label, scale, font_scale)
    rect = rl.Rectangle(rect_or_xy[0], rect_or_xy[1] - h / 2, w, h)
  rl.draw_rectangle_rounded(rect, 1.0, 12, color)
  draw_centered_label(font_bold, label, rect, round(28 * scale), 3.5 * scale, COLORS.WHITE, font_scale)
  return rect


def draw_lead_pill(font_semi_bold, font_bold, readout, x: float, y: float, scale: float = 1.0,
                   align: str = "center", y_mode: str = "top", balanced: bool = False) -> rl.Rectangle:
  """Lead '<distance>   <speed>' in a dark pill, led by a FUSION (purple, radar and vision agree), RADAR (blue) or VISION (red)
  chip; blue and red are the road-dot colours. Vision values carry a '~' and dimmed text. readout = (dist, speed, kind, alpha).
  x is the pill's centre ('center') or left edge ('left'); y its top edge ('top') or vertical middle ('middle').
  Shared by the HUD and the Android Auto car screen. Returns the pill's rectangle.
  balanced (car screen): the chip gets the same margin on every side and the text is centred between chip and right edge."""
  dist_text, speed_text, kind, alpha = readout
  is_radar = kind != "vision"
  a = min(max(alpha, 0.0), 1.0)
  prefix = "" if is_radar else "~"
  text = f"{prefix}{speed_text}   {prefix}{dist_text}"  # speed first, then distance, in every mode
  label = kind.upper()
  size = round(50 * scale)
  text_size = measure_text_cached(font_semi_bold, text, size)
  chip_w, chip_h = source_chip_size(font_bold, label, scale)
  inset, gap, pad_r = 18.0 * scale, 22.0 * scale, 40.0 * scale
  h = max(text_size.y, chip_h) + 22 * scale
  if balanced:
    inset = (h - chip_h) / 2
    gap = pad_r = 28.0 * scale
  w = inset + chip_w + gap + text_size.x + pad_r
  left = x - w / 2 if align == "center" else x
  top = y - h / 2 if y_mode == "middle" else y
  cy = top + h / 2
  rl.draw_rectangle_rounded(rl.Rectangle(left, top, w, h), 1.0, 12, rl.Color(0, 0, 0, 165))
  chip = draw_source_chip(font_bold, label, rl.Rectangle(left + inset, cy - chip_h / 2, chip_w, chip_h), scale, source_chip_color(kind))
  text_a = 1.0 if is_radar else 0.87
  # Centre the capital/digit height on the chip's midline rather than the font's line box.
  _, _, cap_top, cap_h = label_ink_box(font_semi_bold, "H", size * _text_scale(None), 0)
  rl.draw_text_ex(font_semi_bold, text, rl.Vector2(chip.x + chip_w + gap, cy - cap_h / 2 - cap_top), size, 0,
                  rl.Color(255, 255, 255, round(255 * a * text_a)))
  return rl.Rectangle(left, top, w, h)


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self.lead_readout: tuple[str, str, str, float] | None = None  # (distance, speed, 'fusion'|'radar'|'vision', alpha), set by the car screen

    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)

    self._exp_button: ExpButton = ExpButton(UI_CONFIG.button_size, UI_CONFIG.wheel_icon_size)
    self._model_source = ModelSource(scale=3)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    controls_state = sm['controlsState']
    car_state = sm['carState']

    v_cruise_cluster = car_state.vCruiseCluster
    self.set_speed = (
      controls_state.deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
    )
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    if self.is_cruise_set and not ui_state.is_metric:
      self.set_speed *= KM_TO_MILE

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    # Draw the header background
    rl.draw_rectangle_gradient_v(
      int(rect.x),
      int(rect.y),
      int(rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START,
      COLORS.HEADER_GRADIENT_END,
    )

    if self.is_cruise_available:
      self._draw_set_speed(rect)

    self._draw_current_speed(rect)
    self._draw_lead_readout(rect)

    button_x = rect.x + rect.width - UI_CONFIG.border_size - UI_CONFIG.button_size
    button_y = rect.y + UI_CONFIG.border_size
    self._exp_button.render(rl.Rectangle(button_x, button_y, UI_CONFIG.button_size, UI_CONFIG.button_size))
    self._draw_model_source(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    self._model_source.render(rl.Rectangle(rect.x, rect.y, rect.width - UI_CONFIG.border_size, rect.height))

  def user_interacting(self) -> bool:
    return self._exp_button.is_pressed

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if ui_state.status == UIStatus.ENGAGED:
        max_color = COLORS.ENGAGED
      elif ui_state.status == UIStatus.DISENGAGED:
        max_color = COLORS.DISENGAGED
      elif ui_state.status == UIStatus.OVERRIDE:
        max_color = COLORS.OVERRIDE

    max_text = tr("MAX")
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27),
      FONT_SIZES.max_speed,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

  def _draw_lead_readout(self, rect: rl.Rectangle) -> None:
    """Lead '<distance>   <speed>' in a dark pill under the speed unit (see draw_lead_pill)."""
    if self.lead_readout is None:
      return
    # top edge clear of the unit text (centered at 290) and its descenders
    draw_lead_pill(self._font_semi_bold, self._font_bold, self.lead_readout, rect.x + rect.width / 2, 290 + 40)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
