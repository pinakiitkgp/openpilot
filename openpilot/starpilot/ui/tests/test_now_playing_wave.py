"""The cached _wave must draw the same bars as the original per-column formula (git c3a90310d3^)."""
import importlib
import math
import os
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

SWELLS = ((1.0, 70, 14, 70), (-.7, 110, 10, 55))


@pytest.fixture
def card(monkeypatch):
  name = 'openpilot.starpilot.ui.onroad_now_playing_card'
  try:
    module = importlib.import_module(name)
  except ModuleNotFoundError as e:  # no raylib_nb on a Mac: stub the drawing module, only _wave is used here
    if e.name != 'raylib_nb':
      raise
    fake = MagicMock()  # any other rl attribute used at import time is an inert mock
    fake.Color = lambda r, g, b, a: (r, g, b, a)
    fake.Rectangle = lambda x, y, w, h: SimpleNamespace(x=x, y=y, width=w, height=h)
    opendbc = os.path.join(os.path.dirname(__file__), *['..'] * 4, 'opendbc_repo')
    monkeypatch.syspath_prepend(os.path.abspath(opendbc))
    monkeypatch.setitem(sys.modules, 'openpilot.starpilot.ui.raylib', SimpleNamespace(rl=fake))
    monkeypatch.delitem(sys.modules, name, raising=False)
    try:
      module = importlib.import_module(name)
    except ModuleNotFoundError as e2:
      pytest.skip(f'card module needs {e2.name}, run in the Colima UI environment')
    monkeypatch.setitem(sys.modules, name, module)
  return module


def old_wave(left, right, phase, step):
  """Original: x advanced by step from left while x < right; returns (x, rise, width) per bar and swell."""
  bars = []
  for speed, length, height, _alpha in SWELLS:
    x = left
    while x < right:
      rise = height * (.55 + .45 * math.sin(x / length * 2 * math.pi + phase * speed))
      rise *= min(1.0, (x - left) / 30, (right - x) / 30)
      bars.append((x, rise, min(step, right - x)))
      x += step
  return bars


@pytest.mark.parametrize('left,right', [(100, 400), (100, 403.7), (37.5, 250.2), (100.4, 333), (0, 5), (120, 120)])
@pytest.mark.parametrize('phase', [0.0, 1.3, 77.7, 1234.5])
def test_wave_matches_original_formula(card, monkeypatch, left, right, phase):
  drawn = []
  monkeypatch.setattr(card.rl, 'draw_rectangle_rec', lambda rec, color: drawn.append((rec.x, rec.y, rec.width, rec.height)))
  card._wave_columns.clear()
  card._wave(left, right, 200, SimpleNamespace(r=10, g=20, b=30), phase)
  expected = old_wave(left, right, phase, card.WAVE_STEP)
  assert len(drawn) == len(expected)
  for (x, y, w, h), (ex, erise, ew) in zip(drawn, expected):
    assert x == pytest.approx(ex)
    assert w == pytest.approx(ew)
    assert h == pytest.approx(erise, abs=0.4)  # cache key rounds left: phase error is at most half a pixel, under 0.4 px of rise
    assert y == pytest.approx(200 - h)


def test_float_left_does_not_grow_the_cache(card, monkeypatch):
  monkeypatch.setattr(card.rl, 'draw_rectangle_rec', lambda *a: None)
  card._wave_columns.clear()
  for i in range(200):
    card._wave(100 + i * 0.001, 400, 200, SimpleNamespace(r=0, g=0, b=0), 1.0)
  assert len(card._wave_columns) == 2  # one entry per swell
