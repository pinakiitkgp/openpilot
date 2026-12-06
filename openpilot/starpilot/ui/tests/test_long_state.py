"""Static: the shared longitudinal-state, MAX-box and lane-line state functions (no raylib needed)."""
from types import SimpleNamespace

import pytest

from openpilot.starpilot.ui.long_state import (ICBM_SET_SPEED_SCALE, LONG_LABELS, SET_SPEED_PERSISTENCE, icbm_on, lane_style,
                                               long_state, max_box_mode, set_speed_scale, badge_state)


def cp(olc):
  return SimpleNamespace(openpilotLongitudinalControl=olc)


@pytest.mark.parametrize('olc, engaged, icbm, want', [
  (True, True, False, 'alpha'), (True, True, True, 'alpha'),
  (False, True, True, 'icbm'), (False, True, False, 'stock'),
  (True, False, False, None), (False, False, True, None),
])
def test_long_state_truth_table(olc, engaged, icbm, want):
  assert long_state(cp(olc), engaged, icbm) == want
  assert long_state(cp(olc), SimpleNamespace(enabled=engaged), icbm) == want  # selfdriveState form


def test_labels_and_unreadable_cp():
  assert LONG_LABELS == {'alpha': 'Alpha Long', 'icbm': 'Stock Long + ICBM', 'stock': 'Stock Long'}
  assert long_state(object(), True, False) is None


class Params:
  def __init__(self, value=None, raises=False):
    self.value, self.raises = value, raises

  def get_bool(self, key):
    if self.raises:
      raise KeyError(key)  # stands in for UnknownKeyName
    return self.value


def honda_cp(**over):
  from opendbc.car.honda.values import HondaFlags
  base = {'brand': 'honda', 'flags': int(HondaFlags.BOSCH), 'pcmCruise': True, 'openpilotLongitudinalControl': False}
  return SimpleNamespace(**{**base, **over})


def test_icbm_on_needs_the_toggle_and_an_eligible_car_and_unknown_key_reads_off():
  assert icbm_on(honda_cp(), Params(True)) is True
  assert icbm_on(honda_cp(), Params(False)) is False
  assert icbm_on(honda_cp(), Params(raises=True)) is False          # UnknownKeyName -> off
  assert icbm_on(honda_cp(openpilotLongitudinalControl=True), Params(True)) is False
  assert icbm_on(honda_cp(brand='toyota'), Params(True)) is False


def test_set_speed_scale_and_max_box_modes():
  assert (ICBM_SET_SPEED_SCALE, SET_SPEED_PERSISTENCE) == (0.55, 2.5)
  assert set_speed_scale(True, False) == 0.55 and set_speed_scale(True, True) == 1.0 and set_speed_scale(False, False) == 1.0
  # (holds, engaged, sign, recently_changed) -> mode
  assert max_box_mode(True, True, False, False) == 'box'       # persistent, 55% size
  assert max_box_mode(True, True, False, True) == 'box'        # stock-size pop-up after a change
  assert max_box_mode(True, True, True, False) == 'folded'     # into the speed-limit card
  assert max_box_mode(True, True, True, True) == 'box'         # pop-up wins over the fold
  assert max_box_mode(False, True, False, False) == 'hidden'   # not ICBM: unchanged stock behavior
  assert max_box_mode(False, True, True, True) == 'box'
  assert max_box_mode(True, False, False, True) == 'hidden'    # disengaged


@pytest.mark.parametrize('lateral, long_on, override, want', [
  (True, True, False, 'lkas'), (True, False, False, 'lkas'),
  (False, True, False, 'acc'),
  (True, True, True, 'override'), (False, True, True, 'override'), (True, False, True, 'override'),
  (False, False, False, 'off'), (False, False, True, 'off'),
])
def test_lane_style_four_states(lateral, long_on, override, want):
  assert lane_style(lateral, long_on, override) == want


@pytest.mark.parametrize('lead, lateral', [(False, False), (True, False), (False, True), (True, True)])
def test_badge_state_four_combinations(lead, lateral):
  assert badge_state(lead, lateral) == (lead, lateral)


def _sm(lat, long_, gas=False, steer=False, cruise=False):
  from types import SimpleNamespace as NS
  return {'carControl': NS(latActive=lat, longActive=long_), 'carState': NS(steeringPressed=steer, gasPressed=gas, cruiseState=NS(enabled=cruise))}


def test_camera_lane_style_from_messages_uses_the_same_four_states():
  from types import SimpleNamespace as NS
  from openpilot.starpilot.ui.long_state import lane_style_from_sm
  stock, alpha = NS(openpilotLongitudinalControl=False), NS(openpilotLongitudinalControl=True)
  assert lane_style_from_sm(_sm(True, False), stock) == 'lkas'
  assert lane_style_from_sm(_sm(False, False, cruise=True), stock) == 'acc'  # stock ACC engaged, lateral off
  assert lane_style_from_sm(_sm(False, False, cruise=True), alpha) == 'off'  # alpha long: cruiseState alone is not long
  assert lane_style_from_sm(_sm(True, False, steer=True), stock) == 'override'
  assert lane_style_from_sm(_sm(False, False, cruise=True, gas=True), stock) == 'override'
  assert lane_style_from_sm(_sm(False, False), stock) == 'off'
  assert lane_style_from_sm({}, None) == 'off'


def test_draw_state_lane_off_is_todays_fill_and_others_differ(monkeypatch):
  try:
    from openpilot.starpilot.ui import road_colors
    from openpilot.starpilot.ui.raylib import rl
  except Exception as e:  # needs raylib_nb (aarch64 build) or a real pyray plugin
    raise pytest.skip.Exception(f'raylib unavailable here: {e!r}') from e
  fills, lines = [], []
  monkeypatch.setattr(road_colors, 'draw_polygon', lambda rect, pts, color: fills.append(color))
  monkeypatch.setattr(road_colors.rl, 'draw_line_ex', lambda a, b, w, c: lines.append(c), raising=False)
  monkeypatch.setattr(road_colors.rl, 'Vector2', lambda x, y: (x, y), raising=False)
  c = rl.Color(255, 255, 255, 90)
  pts = [(0, 0), (1, 0), (1, 1)]
  for style in ('off', 'lkas', 'override', 'acc'):
    road_colors.draw_state_lane(None, pts, c, style)
  assert fills[0] is c  # off: exactly the color it had
  assert fills[1].a == 230 and (fills[1].r, fills[1].g) == (255, 255)  # lkas: same hue, solid
  assert (fills[2].r, fills[2].g, fills[2].b) == (0x89, 0x92, 0x8D)  # override grey
  assert len(fills) == 3 and len(lines) == 3  # acc: outline only, no fill
