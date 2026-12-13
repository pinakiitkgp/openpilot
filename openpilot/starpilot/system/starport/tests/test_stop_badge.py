"""Static: a stop or slowdown outlines the lead car (red / yellow), and the standalone indicator never crosses the onroad border."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.starpilot.system.starport import projection_theme as theme
from openpilot.starpilot.ui.onroad_cem_gauge import AetherGauge, IndicatorType, merged_cue
from openpilot.starpilot.ui.presentation import FontRole

CONTENT = SimpleNamespace(x=30., y=30., width=1220., height=660.)


class Fonts:
  def measure(self, text, role, size):
    return SimpleNamespace(width=len(text) * size * .6, height=size)

  def draw(self, *args, **kwargs):
    pass


class RecordingRl:
  """Stands in for raylib: records every rounded rectangle so its bounds can be checked."""
  def __init__(self, real):
    self.real, self.rects = real, []

  def __getattr__(self, name):
    if name.startswith('draw_'):
      return lambda *a, **k: None  # no GL window here: drawing is a no-op, shapes are recorded below
    return getattr(self.real, name)

  def draw_rectangle_rounded(self, rect, *a):
    self.rects.append((rect.x, rect.y, rect.width, rect.height))

  draw_rectangle_rounded_lines_ex = draw_rectangle_rounded


def _outline_rects(monkeypatch, cue):
  rec = RecordingRl(theme.rl)
  colors = []
  monkeypatch.setattr(theme, 'rl', rec)
  monkeypatch.setattr(theme, '_fade', lambda c, a: colors.append((c.r, c.g, c.b)) or c)
  theme._cue_outline(640., 600., 120., 105., cue)
  return rec.rects, colors


def test_outline_colour_follows_the_cue(monkeypatch):
  for cue, colour in ((theme.STOPPING, theme.LEAD_RED), (theme.SLOWING, theme.LEAD_YELLOW)):
    rects, colors = _outline_rects(monkeypatch, cue)
    assert rects and set(colors) == {(colour.r, colour.g, colour.b)}


def test_no_outline_without_a_cue(monkeypatch):
  assert _outline_rects(monkeypatch, None)[0] == []


def test_outline_hugs_the_car_and_has_no_text_row(monkeypatch):
  rects, _ = _outline_rects(monkeypatch, theme.STOPPING)
  for x, y, w, h in rects:
    assert x < 640. - 60. and x + w > 640. + 60. and w < 120. * 1.4 and h < 105. * 1.4
  assert not hasattr(theme, '_stop_row')


def _gauge(slowdown, **data):
  state = SimpleNamespace(e2e_slowdown=slowdown)
  return state, SimpleNamespace(**{'text': '', 'indicator_type': IndicatorType.ROAD_CURVE, **data})


def test_gauge_maps_planner_states_to_cues():
  assert merged_cue(*_gauge('Stopping', text='STOPPING', indicator_type=IndicatorType.STOP_LIGHT)) == 'stopping'
  assert merged_cue(*_gauge('Lead vehicle', text='SLOW', indicator_type=IndicatorType.LEAD)) == 'slowing'
  assert merged_cue(*_gauge('Slowing', text='SLOWING')) == 'slowing'
  assert merged_cue(*_gauge('Curve', text='CURVE')) is None
  assert merged_cue(*_gauge(None, text='42', is_numeric=True)) is None


def test_gauge_steps_aside_only_with_a_lead_badge():
  state = SimpleNamespace(e2e_slowdown='Lead vehicle')
  gauge = AetherGauge(Fonts())
  gauge.lead_badge_active = lambda s: False
  gauge.merged_cue = None
  data = SimpleNamespace(text='SLOW', indicator_type=IndicatorType.LEAD)
  assert merged_cue(state, data) == 'slowing'
  gauge.lead_badge_active = lambda s: True
  assert gauge.lead_badge_active(state)


def test_gauge_without_bounds_keeps_its_position():
  gauge = AetherGauge(Mock())
  assert gauge._clamped_cx(5., SimpleNamespace(text='STOPPING', is_numeric=False)) == 5.


@pytest.mark.parametrize('cx', [-100., 40., 640., 1300.])
def test_gauge_standalone_stop_ink_stays_inside_bounds(cx):
  gauge = AetherGauge(Fonts())
  gauge.bounds = CONTENT
  data = SimpleNamespace(text='STOPPING', is_numeric=False)
  out = gauge._clamped_cx(cx, data)
  text_w = Fonts().measure('STOPPING', FontRole.BOLD, int(32 * 1.5)).width
  assert out - text_w / 2 >= CONTENT.x - .01
  assert out + text_w / 2 <= CONTENT.x + CONTENT.width + .01


@pytest.mark.parametrize('cx', [-100., 40., 640., 1300.])
def test_gauge_numeric_value_with_reduction_stays_inside_bounds(cx):
  gauge = AetherGauge(Fonts())
  gauge.bounds = CONTENT
  data = SimpleNamespace(text='65', unit='mph', reduction_text='-12', is_numeric=True)
  out = gauge._clamped_cx(cx, data)
  text_w = Fonts().measure('65', FontRole.BOLD, int(50 * 1.5)).width
  red_w = Fonts().measure('-12', FontRole.MEDIUM, int(22 * 1.5)).width
  assert out - text_w / 2 >= CONTENT.x - .01
  assert out + text_w / 2 + 9. + red_w <= CONTENT.x + CONTENT.width + .01
