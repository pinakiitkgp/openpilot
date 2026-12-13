"""Static: a stop or slowdown outlines the lead car (red / yellow), and the standalone indicator never crosses the onroad border."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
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


def _alpha(h=60, w=80):
  """A car-ish blob: a body with a roof bump, plus a faint ground shadow row that must not be outlined."""
  a = np.zeros((h, w), np.uint8)
  a[20:50, 10:70] = 255  # body
  a[8:20, 25:55] = 255   # cabin
  a[50:56, 10:70] = 97   # shadow, alpha ~.38
  return a


def test_silhouette_follows_the_alpha_edge_not_a_box():
  alpha = _alpha()
  arr, pad = theme.cue_silhouette(alpha, 80 * theme.SPRITE_CAR_WIDTH)
  out = arr[..., 3]
  assert arr.shape[:2] == (alpha.shape[0] + 2 * pad, alpha.shape[1] + 2 * pad)
  stroke = max(2, int(80 * theme.SPRITE_CAR_WIDTH * theme.CUE_STROKE))
  # solid ring right outside the body edge and above the cabin roof...
  assert out[pad + 30, pad + 10 - 2] > 200 and out[pad + 8 - 2, pad + 40] > 200
  # ...but the cabin's shoulders stay hugged: beside the cabin, above the body, the ring is only stroke-thin
  assert out[pad + 14, pad + 25 - stroke - 4] < out[pad + 14, pad + 25 - 1]
  # glow fades with distance and ends inside the padding
  row = out[pad + 30, :pad + 10]
  assert all(row[i] <= row[i + 1] for i in range(len(row) - 1)) and row[0] < 10
  # the faint shadow row is not part of the car: nothing solid hugs it
  assert out[pad + 56 + 4, pad + 40] < 200
  assert out[pad + 30, pad + 40] > 200  # behind the body itself, covered by the car sprite


def test_silhouette_is_white_so_the_cue_colour_tints_it():
  arr, _ = theme.cue_silhouette(_alpha(), 72.)
  assert (arr[..., :3] == 255).all()


def _drawn(monkeypatch, cue):
  calls = []
  tex = SimpleNamespace(width=100, height=80)
  monkeypatch.setattr(theme, 'lead_silhouette', lambda fonts, name, w: (tex, 7))
  monkeypatch.setattr(theme.rl, 'draw_texture_pro', lambda t, src, dest, origin, rot, color: calls.append((dest, color)))
  theme._cue_outline(Fonts(), 100, 50., 40., cue)
  return calls


def test_outline_colour_follows_the_cue(monkeypatch):
  for cue, colour in ((theme.STOPPING, theme.LEAD_RED), (theme.SLOWING, theme.LEAD_YELLOW)):
    (dest, color), = _drawn(monkeypatch, cue)
    assert (color.r, color.g, color.b) == (colour.r, colour.g, colour.b)
    assert (dest.x, dest.y) == (50. - 7, 40. - 7)  # padded texture is centred on the sprite


def test_no_outline_without_a_cue(monkeypatch):
  assert _drawn(monkeypatch, None) == []


def test_no_outline_when_the_silhouette_cannot_be_built(monkeypatch):
  monkeypatch.setattr(theme, 'lead_silhouette', lambda *a: None)
  theme._cue_outline(Fonts(), 100, 0., 0., theme.STOPPING)  # must not raise or draw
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
