"""Static: a stop folds into the lead badge, and neither it nor the standalone indicator crosses the onroad border."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.starpilot.system.starport import projection_theme as theme
from openpilot.starpilot.ui.onroad_cem_gauge import AetherGauge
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


@pytest.mark.parametrize('cx', [CONTENT.x - 40., CONTENT.x + 10., 640., CONTENT.x + CONTENT.width + 40.])
def test_stop_row_stays_inside_the_content_rect(monkeypatch, cx):
  rec = RecordingRl(theme.rl)
  monkeypatch.setattr(theme, 'rl', rec)
  monkeypatch.setattr(theme, 'draw_halo_text', lambda *a, **k: None)
  theme._stop_row(Fonts(), CONTENT, cx, 600., 120., SimpleNamespace(text='STOPPING'))
  assert rec.rects
  for x, y, w, h in rec.rects:
    assert x >= CONTENT.x - .01 and x + w <= CONTENT.x + CONTENT.width + .01
    assert y >= CONTENT.y - .01 and y + h <= CONTENT.y + CONTENT.height + .01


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
