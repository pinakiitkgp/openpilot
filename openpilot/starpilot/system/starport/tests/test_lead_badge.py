"""Static: the LEAD badge's braking / pulling-away state, held so a noisy radar acceleration does not flicker it."""
import gc
import struct
from types import SimpleNamespace

import pytest

from openpilot.starpilot.system.starport import projection_theme as theme
from openpilot.starpilot.ui.raylib import rl as shared_rl
from openpilot.starpilot.system.starport.projection_theme import (BRAKING, PULLING_AWAY, STEADY, LeadTrend,
                                                                       LeadView, gap_bars)


def run(samples, dt=.05):
  """Feed (a_lead, v_rel) pairs; the XCP lead speed integrates a_lead, so the differenced speed agrees with it."""
  clock = [0.]
  trend = LeadTrend(clock=lambda: clock[0])
  states, v_lead = [], 20.
  for a_lead, v_rel in samples:
    states.append(trend.update(LeadView(30., v_rel, a_lead, 20., v_lead)))
    v_lead += a_lead * dt
    clock[0] += dt
  return states


def test_steady_lead_stays_yellow():
  assert set(run([(.3, 0.), (-.6, -.2), (.5, .3)] * 40)) == {STEADY}


def test_braking_needs_three_tenths_and_holds_through_a_blip():
  states = run([(-1.4, -1.)] * 6 + [(-1.4, -1.)] * 10 + [(-.5, -1.)] * 4 + [(.1, 0.)] * 30)
  assert states[5] == STEADY            # 0.25 s of braking is not enough
  assert states[7] == BRAKING           # 0.35 s is
  assert states[17] == BRAKING          # -0.5 is still inside the -0.35 release band
  assert states[20 + 10] == BRAKING     # 0.5 s after it eased off: held
  assert states[-1] == STEADY           # 0.8 s after it eased off: cleared


def test_alternating_noise_never_turns_red():
  assert BRAKING not in run([(-1.2, 0.), (.8, 0.)] * 60)  # aLeadK swings, the lead's speed barely moves


def test_gentle_slowdown_now_turns_red():
  assert run([(-.8, -.5)] * 12)[-1] == BRAKING  # -0.8 m/s^2: under the old -1.0 bar, over the new -0.7


def _speed_run(speeds, a_lead=0., xcp=True, dt=.05):
  clock = [0.]
  trend = LeadTrend(clock=lambda: clock[0])
  states = []
  for v in speeds:
    lead = LeadView(30., v - 20., a_lead, 20., v) if xcp else LeadView(30., v - 20., a_lead, 20.)
    states.append(trend.update(lead))
    clock[0] += dt
  return states


@pytest.mark.parametrize('xcp', [True, False])
def test_differenced_lead_speed_beats_a_lagging_alead(xcp):
  # aLeadK still reads 0 while the lead's speed falls at 1.5 m/s^2 (XCP speed, or vEgo + vRel without it)
  states = _speed_run([20. - 1.5 * .05 * i for i in range(20)], xcp=xcp)
  assert states[-1] == BRAKING


def test_differenced_speed_overrides_a_noisy_alead_once_it_has_history():
  states = _speed_run([20.] * 30, a_lead=-1.5)  # aLeadK says braking, the speed is flat
  assert states[-1] == STEADY


def test_a_speed_gap_reseeds_instead_of_spiking():
  clock = [0.]
  trend = LeadTrend(clock=lambda: clock[0])
  for v in [20.] * 10:
    trend.update(LeadView(30., 0., 0., 20., v)); clock[0] += .05
  clock[0] += 2.  # dropout
  for _ in range(4):
    assert trend.update(LeadView(30., -5., 0., 20., 15.)) == STEADY; clock[0] += .05


def test_pulling_away_needs_the_gap_opening():
  assert PULLING_AWAY not in run([(1., -.5)] * 40)  # speeding up but still closing
  assert run([(1., 1.)] * 40)[-1] == PULLING_AWAY


def test_braking_overrides_pulling_away_without_waiting_out_the_hold():
  # 20 braking samples: the TAU low-pass on the differenced lead speed takes ~0.4 s to cross BRAKE_ON plus the .3 s ENTER;
  # waiting out the pulling-away LEAVE hold instead would take ~24 samples, so this still proves the override
  states = run([(1., 1.)] * 20 + [(-2., -.5)] * 20)
  assert states[19] == PULLING_AWAY and states[-1] == BRAKING


def test_lost_or_bad_lead_resets():
  clock = [0.]
  trend = LeadTrend(clock=lambda: clock[0])
  for _ in range(20):
    trend.update(LeadView(30., -1., -2., 20.))
    clock[0] += .05
  assert trend.state == BRAKING
  assert trend.update(None) == STEADY
  assert trend.update(LeadView(30., float('nan'), -2., 20.)) == STEADY


@pytest.mark.parametrize('personality, bars', (('aggressive', 1), ('standard', 2), ('relaxed', 3), (0, 1), (1, 2), (2, 3), (None, 2)))
def test_gap_bars_follow_the_personality(personality, bars):
  assert gap_bars(personality) == bars


def test_gap_bars_take_the_capnp_enum():
  from cereal import log
  for name, bars in (('aggressive', 1), ('standard', 2), ('relaxed', 3)):
    assert gap_bars(log.LongitudinalPersonality.schema.enumerants[name]) == bars


def test_glow_passes_a_vector2_centre(monkeypatch):
  # raylib_nb takes (Vector2, radius, inner, outer); passing ints there killed the car view.
  calls = []
  fake = SimpleNamespace(Vector2=lambda x, y: ('v', x, y), draw_circle_gradient=lambda *a: calls.append(a))
  monkeypatch.setattr(theme, 'rl', fake)
  theme._glow(10.6, 20.2, 5., 'in', 'out')
  assert calls == [(('v', 10.6, 20.2), 5., 'in', 'out')]


# Static: the badge mimics the Honda cluster's following-distance display with a render of Peter's Civic.
CONTENT = SimpleNamespace(x=40., y=30., width=1200., height=500.)


class Fonts:
  """Stands in for BitmapFonts (one per graphics context, weakref-able); any text drawn through it is recorded."""
  def __init__(self):
    self.text = []

  def __getattr__(self, name):
    return lambda *a, **k: self.text.append((name, a))


class Raylib:
  """Real shared-raylib types and constants; every draw / load / unload call is recorded instead of touching a GL context."""
  def __init__(self):
    self.calls = []

  def __getattr__(self, name):
    if name.startswith(('draw_', 'rl_', 'unload_', 'load_', 'image_', 'set_texture')):
      return lambda *a: self.calls.append((name, a))
    if name == 'is_image_valid':
      return lambda image: getattr(image, 'data', None) is not None
    return getattr(shared_rl, name)

  def named(self, name):
    return [a for n, a in self.calls if n == name]


@pytest.fixture
def rl(monkeypatch):
  fake = Raylib()
  monkeypatch.setattr(theme, 'rl', fake)
  return fake


def texture(width, height=None):
  return SimpleNamespace(id=1, width=width, height=round(width * 247 / 256) if height is None else height)


@pytest.mark.parametrize('personality', ['aggressive', 'standard', 'relaxed'])
def test_one_bar_per_distance_setting(personality):
  assert len(theme.badge_geometry(CONTENT, personality)['bars']) == gap_bars(personality)


def test_car_is_closer_and_larger_at_one_bar():
  near, mid, far = (theme.badge_geometry(CONTENT, p) for p in ('aggressive', 'standard', 'relaxed'))
  assert near['car_width'] > mid['car_width'] > far['car_width']
  assert near['car_ground'] > mid['car_ground'] > far['car_ground']  # lower on screen is nearer


@pytest.mark.parametrize('personality', ['aggressive', 'standard', 'relaxed'])
def test_car_sits_just_past_the_last_bar(personality):
  g = theme.badge_geometry(CONTENT, personality)
  next_bar = 1 + len(g['bars']) * theme.GAP_STEP  # the car's tyres stand where one more bar would start
  assert g['y'](next_bar + theme.BAR_DEPTH) < g['car_ground'] < g['y'](next_bar) < g['y'](g['bars'][-1][1])
  near_edges = [g['y'](near) for near, _ in g['bars']]
  assert near_edges == sorted(near_edges, reverse=True)  # the first bar is the nearest one



# Static: on Peter's 800x480 car screen (a 1860x1116 canvas) with the speed card where he placed it, the badge's near
# bar and left lane line ran into the card's right edge (2026-10-29 photo).
SCREEN = SimpleNamespace(x=0., y=0., width=1860., height=1116.)
CARD_WIDTH = 488  # the speed card's width in these geometry cases (the card itself is upstream's, see card_rect)
PETER_CARD = (81, 210, 81 + CARD_WIDTH, 210 + 460 + 20)


def road_span(g):
  half = g['lane'] + max(1.5, g['unit'] * .085) / 2
  return g['cx'] - half, g['cx'] + half


def test_badge_used_to_overlap_the_speed_card():
  assert road_span(theme.badge_geometry(SCREEN, 'standard'))[0] < PETER_CARD[2]


@pytest.mark.parametrize('personality', ['aggressive', 'standard', 'relaxed'])
def test_badge_slides_right_off_the_speed_card(personality):
  g = theme.badge_geometry(SCREEN, personality, PETER_CARD)
  assert road_span(g)[0] == pytest.approx(PETER_CARD[2] + theme.CARD_CLEARANCE)
  assert g['cx'] == theme.badge_geometry(SCREEN, 'standard', PETER_CARD)['cx']  # no hop when the setting changes


def test_badge_stays_put_when_the_card_is_clear_of_it():
  home = theme.badge_geometry(SCREEN, 'standard')['cx']
  below = (81, 700, 81 + CARD_WIDTH, 1100)
  assert theme.badge_geometry(SCREEN, 'standard', below)['cx'] == home
  assert theme.badge_geometry(SCREEN, 'standard', None)['cx'] == home


def test_badge_slides_left_off_a_card_on_its_right():
  home = theme.badge_geometry(SCREEN, 'standard')['cx']
  card = (home - 40, 150, home - 40 + CARD_WIDTH, 650)
  assert road_span(theme.badge_geometry(SCREEN, 'standard', card))[1] == pytest.approx(card[0] - theme.CARD_CLEARANCE)


def test_card_rect_only_while_the_card_draws(monkeypatch):
  saved = {'enabled': True, 'x': 81, 'y': 210}
  mode = SimpleNamespace(mode='speed')
  monkeypatch.setattr(theme, 'placement', lambda customization, profile, key: saved)
  monkeypatch.setattr(theme, 'cruise_size', lambda placed, customization: (400, 300))
  monkeypatch.setattr(theme, 'resolve_unified_speed', lambda state: mode)
  state = SimpleNamespace(customization={})
  assert theme.card_rect(state) == (81, 210, 481, 510)
  saved['enabled'] = False
  assert theme.card_rect(state) is None
  saved['enabled'] = True
  mode.mode = 'hidden'
  assert theme.card_rect(state) is None


def test_overlay_passes_the_card_to_the_badge(monkeypatch):
  seen = []
  monkeypatch.setattr(theme, 'card_rect', lambda state: PETER_CARD)
  monkeypatch.setattr(theme, 'draw_long_chips', lambda *a: None)
  monkeypatch.setattr(theme, 'lead_badge', lambda *a, **k: seen.append(k['avoid']))
  state = SimpleNamespace(appearance=SimpleNamespace(show_lead_indicator=True))
  theme.overlay(Fonts(), SCREEN, state, True)
  assert seen == [PETER_CARD]


def test_badge_placement_pins_under_the_card(monkeypatch):
  card = (88, 75, 576, 243)
  state = SimpleNamespace(customization={})
  monkeypatch.setattr(theme, 'card_rect', lambda state: card)
  anchor = theme.badge_anchor(state, SCREEN)
  assert theme.badge_placement(state, SCREEN) == (card, anchor)
  assert anchor[0] == card[0] and anchor[1] >= card[3] + theme.CARD_CLEARANCE  # left ink edge on the card's, below it
  monkeypatch.setattr(theme, 'card_rect', lambda state: None)
  assert theme.badge_placement(state, SCREEN) == (None, None)


def test_no_lead_word(rl, monkeypatch):
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: texture(width))
  fonts = Fonts()
  for personality in ('aggressive', 'relaxed'):
    for state in (theme.STEADY, theme.BRAKING, theme.PULLING_AWAY):
      theme.lead_badge(fonts, CONTENT, True, LeadView(30., -1., -3., 20.), state, now=0., personality=personality)
  assert fonts.text == [] and not [n for n, _ in rl.calls if 'text' in n.split('_')]


def _lines(rl):
  return rl.named('draw_line_ex')


def test_badge_is_always_drawn_and_a_missing_lead_is_an_outline_car(rl):
  # Peter 2026-11-28: always shown onroad; car filled with a lead, outline without
  theme.lead_badge(Fonts(), CONTENT, False, personality='standard')
  assert rl.calls and not rl.named('draw_texture_pro') and not rl.named('draw_circle_gradient')
  rgba = lambda c: (c.r, c.g, c.b, c.a)  # real raylib Colors compare by identity, so compare the channels
  outline = [a for a in _lines(rl) if rgba(a[3]) == rgba(theme._fade(theme.BAR_FILL, 220))]
  assert len(outline) > 8


@pytest.mark.parametrize('lead', [False, True])
@pytest.mark.parametrize('lane', ['lkas', 'acc', 'override', 'off'])
def test_four_lane_states_by_two_lead_states_draw(rl, monkeypatch, lane, lead):
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: texture(width))
  theme.lead_badge(Fonts(), CONTENT, lead, None, theme.STEADY, now=0., personality='standard', lane_state=lane)
  assert rl.calls


def test_lane_line_looks_differ_by_state(rl):
  def draw(style):
    rl.calls.clear()
    fills = []
    real = theme._fill
    theme._fill = lambda *a: (fills.append(a[1]), real(*a))[1]
    try:
      theme._lane_line(600., -1, 200., lambda z: 500. - 20. * z, 4., style)
    finally:
      theme._fill = real
    return len(fills), [a[3] for a in _lines(rl)] + [c for c in fills if not callable(c)]  # a filled dash's ink is its fill
  lkas, acc, override, off = (draw(s) for s in ('lkas', 'acc', 'override', 'off'))
  assert lkas[0] == 4 and acc[0] == 0 and override[0] == 4  # dashed (every other segment); active dashes filled, standby hollow
  assert theme.LANE_OVERRIDE in override[1] and theme.LANE_OVERRIDE not in lkas[1]
  assert theme.LANE_EDGE in lkas[1] and theme.LANE_EDGE in acc[1] and theme.LANE_EDGE not in off[1]  # crisp dark edge
  assert theme.LANE_ACC in acc[1] and theme.BAR_FILL not in acc[1]   # hollow outline is neutral grey
  assert theme.LANE_LKAS in lkas[1] and theme.LANE_LKAS not in acc[1]  # filled dashes are white
  assert min(theme.LANE_LKAS.r, theme.LANE_LKAS.g, theme.LANE_LKAS.b) > 230  # cluster white, not the old green


def _triangles(rl):
  return [[(v.x, v.y) for v in a[:3]] for n, a in rl.calls if n == 'draw_triangle']


def _area2(tri):
  return sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(tri, tri[1:] + tri[:1]))


def test_fill_triangles_face_front_for_either_winding(rl):
  # rlgl culls back faces (front = CCW after its y-flipped ortho), so every triangle must have a negative raw
  # shoelace in y-down screen coordinates. Before 2026-11-30 a counter-clockwise quad came out back-facing and
  # vanished, which is why the lkas lane strips on the badge looked hollow.
  quad = [(0., 10.), (10., 10.), (8., 0.), (2., 0.)]  # bottom-left, bottom-right, top-right, top-left: _lane_line's order
  for points in (quad, quad[::-1]):
    rl.calls.clear()
    theme._fill(points, lambda _: theme.BAR_FILL)
    tris = _triangles(rl)
    assert len(tris) >= 4 and all(_area2(t) < 0 for t in tris)


def test_lkas_lane_strip_fill_faces_front(rl):
  theme._lane_line(600., -1, 200., lambda z: 500. - 20. * z, 4., 'lkas')
  tris = _triangles(rl)
  assert tris and all(_area2(t) < 0 for t in tris)


def test_long_chips_draw_max_only_without_an_alert_or_the_card(monkeypatch):
  fonts = Fonts()
  quiet = SimpleNamespace(alert=SimpleNamespace(size=theme.AlertSize.NONE))
  monkeypatch.setattr(theme, 'card_rect', lambda state: None)
  theme.draw_long_chips(fonts, CONTENT, quiet, 'Stock Long + ICBM', '65')
  assert [a[0] for _, a in fonts.text] == ['MAX 65']  # the long label now sits above the watermark
  assert fonts.text[0][1][2] == round(60 * 0.55)  # the MAX chip is 55% size while ICBM holds
  fonts.text.clear()
  monkeypatch.setattr(theme, 'card_rect', lambda state: (0, 0, 10, 10))  # the card already shows MAX SET
  theme.draw_long_chips(fonts, CONTENT, quiet, 'Stock Long', '65')
  assert fonts.text == []
  theme.draw_long_chips(fonts, CONTENT, SimpleNamespace(alert=SimpleNamespace(size=theme.AlertSize.SMALL)), None, '65')
  assert fonts.text == []


def test_long_label_sits_right_aligned_above_the_watermark():
  class MeasuredFonts(Fonts):
    def measure(self, text, role, size):
      return SimpleNamespace(width=len(text) * 10)
  fonts = MeasuredFonts()
  quiet = SimpleNamespace(alert=SimpleNamespace(size=theme.AlertSize.NONE))
  theme.draw_long_label(fonts, 'BRAND', quiet, 'Alpha Long', 1710, 990)
  *halo, (name, (text, role, size, x, y, _)) = fonts.text  # dark halo first, white text last (on top)
  assert len(halo) == len(theme.HALO_OFFSETS) and all(h[1][0] == 'Alpha Long' and h[1][5] == theme.HALO for h in halo)
  assert (name, text, role, size) == ('draw', 'Alpha Long', theme.FontRole.SEMI_BOLD, 30)  # not the brand font: 7.1.0's Sora-800 has 10 glyphs
  assert x + len('Alpha Long') * 10 == 1710 + len('StarPilot') * 10  # right edges line up
  assert y < 990
  fonts.text.clear()
  theme.draw_long_label(fonts, 'BRAND', SimpleNamespace(alert=SimpleNamespace(size=theme.AlertSize.SMALL)), 'Alpha Long', 1710, 990)
  theme.draw_long_label(fonts, 'BRAND', quiet, None, 1710, 990)
  assert fonts.text == []


def test_sprite_stands_on_the_road_inside_the_screen(rl, monkeypatch):
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: texture(width))
  for personality in ('aggressive', 'standard', 'relaxed'):
    rl.calls.clear()
    theme.lead_badge(Fonts(), CONTENT, True, None, theme.STEADY, now=0., personality=personality)
    (sprite, _, dest, _, _, tint), = rl.named('draw_texture_pro')
    g = theme.badge_geometry(CONTENT, personality)
    assert dest.y + dest.height * theme.SPRITE_GROUND == pytest.approx(g['car_ground'], abs=1.)
    assert dest.width * theme.SPRITE_CAR_WIDTH == pytest.approx(g['car_width'], abs=1.)
    assert dest.y >= CONTENT.y and abs(dest.x + dest.width / 2 - g['cx']) <= 1.
    assert (tint.r, tint.g, tint.b, tint.a) == (255, 255, 255, 255)


def test_brake_lamps_light_and_pulse_when_braking_hard(rl, monkeypatch):
  loaded = []
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: loaded.append(path.name) or texture(width))
  fonts = Fonts()
  theme.lead_badge(fonts, CONTENT, True, LeadView(30., -1., -1., 20.), theme.BRAKING, now=0., personality='standard')
  base, lit = rl.named('draw_texture_pro')
  assert loaded == [theme.LEAD_SPRITE, theme.LEAD_SPRITE_BRAKE] and lit[5].a == 255
  rl.calls.clear()
  theme.lead_badge(fonts, CONTENT, True, LeadView(30., -1., -3., 20.), theme.BRAKING, now=.45 * .75,
                   personality='standard')
  assert rl.named('draw_texture_pro')[1][5].a == 0  # hard braking: the lit frame pulses


@pytest.mark.parametrize('v_ego, v_rel, lit', [(0., 0., True), (8., -7.8, True), (20., -1., False),
                                                 (.2, .8, True), (0., 1.5, False)])
def test_brake_lamps_stay_lit_while_the_lead_is_stopped(rl, monkeypatch, v_ego, v_rel, lit):
  loaded = []
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: loaded.append(path.name) or texture(width))
  theme.lead_badge(Fonts(), CONTENT, True, LeadView(12., v_rel, 0., v_ego), theme.STEADY, now=0., personality='standard')
  assert (theme.LEAD_SPRITE_BRAKE in loaded) is lit
  if lit:
    assert rl.named('draw_texture_pro')[1][5].a == 255  # steady, no pulse


def test_stopped_needs_a_real_lead():
  assert not theme.lead_stopped(None)
  assert not theme.lead_stopped(LeadView(12., float('nan'), 0., 0.))

def test_vector_car_when_the_sprite_will_not_load(rl, monkeypatch):
  drawn = []
  monkeypatch.setattr(theme, '_vector_car', lambda *a: drawn.append(a))
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: None)
  theme.lead_badge(Fonts(), CONTENT, True, None, theme.STEADY, now=0., personality='standard')
  assert len(drawn) == 1 and rl.named('draw_texture_pro') == []


def test_vector_car_when_loading_raises_and_no_retry_each_frame(rl, monkeypatch):
  tries, drawn = [], []
  def boom(path, width):
    tries.append(width)
    raise OSError('no GL context')
  monkeypatch.setattr(theme, '_vector_car', lambda *a: drawn.append(a))
  monkeypatch.setattr(theme, '_load_sprite', boom)
  fonts = Fonts()
  for _ in range(5):
    theme.lead_badge(fonts, CONTENT, True, None, theme.STEADY, now=0., personality='standard')
  assert len(drawn) == 5 and len(tries) == 1


def test_vector_car_when_the_fonts_cannot_key_the_cache(rl, monkeypatch):
  drawn = []
  monkeypatch.setattr(theme, '_vector_car', lambda *a: drawn.append(a))
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: texture(width))
  theme.lead_badge(SimpleNamespace(), CONTENT, True, None, theme.STEADY, now=0., personality='standard')
  assert len(drawn) == 1


def test_sprite_cache_is_per_context_and_bounded(rl, monkeypatch):
  loads = []
  monkeypatch.setattr(theme, '_load_sprite', lambda path, width: loads.append(width) or texture(width))
  first, second = Fonts(), Fonts()
  a = theme.lead_sprite(first, theme.LEAD_SPRITE, 100)
  assert theme.lead_sprite(first, theme.LEAD_SPRITE, 100.4) is a and loads == [100]
  assert theme.lead_sprite(second, theme.LEAD_SPRITE, 100) is not a and loads == [100, 100]
  for width in range(101, 101 + theme.SPRITE_CACHE):
    theme.lead_sprite(first, theme.LEAD_SPRITE, width)
  assert rl.named('unload_texture') == [(a,)] and len(theme._sprites[first]) == theme.SPRITE_CACHE
  del first
  gc.collect()
  assert len(theme._sprites) == 1  # the closed context's textures are not kept


def test_load_shrinks_on_the_cpu_and_frees_the_image(rl, monkeypatch):
  image = SimpleNamespace(data=object(), width=256, height=247)
  calls = []
  monkeypatch.setattr(rl, 'load_image', lambda path: calls.append(('load', path)) or image, raising=False)
  monkeypatch.setattr(rl, 'load_texture_from_image', lambda img: SimpleNamespace(id=9), raising=False)
  tex = theme._load_sprite(theme.LEAD_SPRITE_DIR / theme.LEAD_SPRITE, 128)
  assert tex.id == 9 and rl.named('image_resize') == [(image, 128, 124)] and rl.named('unload_image') == [(image,)]
  assert rl.named('set_texture_filter') == [(tex, shared_rl.TextureFilter.TEXTURE_FILTER_BILINEAR)]
  monkeypatch.setattr(rl, 'load_texture_from_image', lambda img: SimpleNamespace(id=0), raising=False)
  assert theme._load_sprite(theme.LEAD_SPRITE_DIR / theme.LEAD_SPRITE, 128) is None
  assert theme._load_sprite(theme.LEAD_SPRITE_DIR / 'missing.png', 128) is None and len(calls) == 2


@pytest.mark.parametrize('name', [theme.LEAD_SPRITE, theme.LEAD_SPRITE_BRAKE])
def test_sprites_ship_as_matching_rgba_pngs(name):
  head = (theme.LEAD_SPRITE_DIR / name).read_bytes()[:26]
  assert head[:8] == b'\x89PNG\r\n\x1a\n'
  assert struct.unpack('>II', head[16:24]) == (256, 247) and head[25] == 6  # 8-bit RGBA, one crop for both


# --- mode button: upstream chill wheel / experimental icon from one state source ---

def _mode_state(experimental=False, available=True, configured=None, effective=None):
  return SimpleNamespace(experimental_enabled=experimental, experimental_available=available,
                         conditional_configured=configured, conditional_effective=effective,
                         customization={})


def test_mode_icon_state_source_matches_the_comma_screen():
  from openpilot.starpilot.conditional_mode.policy import ModeChoice
  assert theme.experimental_in_effect(_mode_state(False)) is False                       # chill
  assert theme.experimental_in_effect(_mode_state(True)) is True                         # experimental
  assert theme.experimental_in_effect(_mode_state(True, configured=ModeChoice.STOCK)) is True
  # Conditional: the mode actually in effect wins over the saved flag, as ui/onroad.py driving_mode_description reads it.
  assert theme.experimental_in_effect(_mode_state(False, configured=ModeChoice.CEM, effective=SimpleNamespace(effective_experimental=True))) is True
  assert theme.experimental_in_effect(_mode_state(True, configured=ModeChoice.CEM, effective=SimpleNamespace(effective_experimental=False))) is False
  assert theme.experimental_in_effect(_mode_state(True, configured=ModeChoice.CEM)) is False  # conditional, nothing reported: chill


def test_mode_badge_draws_wheel_for_chill_and_experimental_art_for_experimental(monkeypatch):
  drawn = []
  wheel = SimpleNamespace(_texture=None, render=lambda content, state: drawn.append('wheel'), close=lambda: drawn.append('wheel_closed'))
  badge = theme.ModeBadge(wheel, '/unused')
  monkeypatch.setattr(badge, '_experimental_texture', lambda: 'exp_texture')
  monkeypatch.setattr(theme, 'wheel_box', lambda content, state: SimpleNamespace(x=0, y=0, width=192, height=192))
  monkeypatch.setattr(theme, 'rgba', lambda *_a: (0, 0, 0, 166))
  monkeypatch.setattr(theme.rl, 'draw_circle', lambda *_a: drawn.append('circle'))
  monkeypatch.setattr(theme.rl, 'draw_texture_pro', lambda texture, *a: drawn.append((texture, a[-1].a)))
  badge.render(None, _mode_state(False))
  assert drawn == ['wheel']
  drawn.clear()
  badge.render(None, _mode_state(True))
  assert drawn == ['circle', ('exp_texture', 255)]
  drawn.clear()
  badge.render(None, _mode_state(True, available=False))   # a tap is refused on stock ACC: dimmed like ExpButton
  assert drawn[-1] == ('exp_texture', 180)


def test_mode_badge_in_the_horizon_layout_is_a_bare_icon_at_the_wheel_centre(monkeypatch):
  drawn = []
  wheel = SimpleNamespace(_texture=None, render=lambda content, state: drawn.append('wheel'), close=lambda: None)
  badge = theme.ModeBadge(wheel, '/unused')
  monkeypatch.setattr(badge, '_experimental_texture', lambda: 'exp_texture')
  monkeypatch.setattr(theme, 'horizon_wheel_center', lambda state: (1000., 900.))
  monkeypatch.setattr(theme, 'widget_size', lambda *a: (192, 0))
  monkeypatch.setattr(theme.rl, 'draw_circle', lambda *_a: drawn.append('circle'))
  monkeypatch.setattr(theme.rl, 'draw_texture_pro', lambda texture, src, dst, *a: drawn.append((texture, dst.x, dst.y, dst.width)))
  state = _mode_state(True)
  state.horizon_layout = True
  badge.render(None, state)
  assert drawn == [('exp_texture', 1000. - 52, 900. - 52, 104.)]  # 192 * 104 / 192, centred, no circle
  drawn.clear()
  state = _mode_state(False)
  state.horizon_layout = True
  badge.render(None, state)
  assert drawn == ['wheel']


def test_tap_emits_the_request_only_when_available():
  from dataclasses import replace
  from openpilot.starpilot.system.starport.projection_geometry import projection_geometry
  from openpilot.starpilot.system.starport.projection_layout import default_layout_for_viewport, projection_customization
  from openpilot.starpilot.ui.onroad_customization import default_document, offset, widget_size
  from openpilot.starpilot.ui.onroad_state import OnroadInput, OnroadRequest, OnroadState, SpeedLimitObservation
  import dataclasses
  if not dataclasses.is_dataclass(OnroadState):
    pytest.skip('onroad_state is stubbed (rlstub); runs under rlstub2 or the real build')
  geometry = projection_geometry(1280, 720)
  width = geometry.logical_width
  customization = projection_customization(default_layout_for_viewport((width, geometry.logical_height)), default_document())
  base = replace(OnroadState(True, True, 15, 80, SpeedLimitObservation()), customization=customization, viewport_width=width)
  dx, dy = offset(customization, 'large', 'steering_wheel')
  size, _ = widget_size(customization, 'large', 'steering_wheel')
  x, y = width - 146 - 96 + dx + size / 2, 45 + dy + size / 2
  for available, experimental, expected in ((True, False, [OnroadRequest('set_experimental', True, '')]),
                                            (True, True, [OnroadRequest('set_experimental', False, '')]),
                                            (False, False, [])):
    emitted = []
    gesture = OnroadInput(emitted.append)
    state = replace(base, experimental_available=available, experimental_enabled=experimental)
    gesture.press(x, y, state)
    gesture.release(x, y, state)
    assert emitted == expected


def test_missing_lead_outline_is_car_shaped_not_a_box():
  xs = {fy: [abs(fx) for fx, y in theme.CAR_OUTLINE if y == fy] for _, fy in theme.CAR_OUTLINE}
  assert max(xs[0.]) < max(xs[.53])        # roof narrower than the body
  assert max(abs(fx) for fx, _ in theme.CAR_OUTLINE) > .5  # mirrors stick out past the body
  assert min(xs[1.]) > 0                   # a gap between the tires, not a flat bottom
  assert len(theme.CAR_OUTLINE) > 4


_GL_PROBE = """
import sys
from pathlib import Path
from types import SimpleNamespace
from openpilot.starpilot.ui.raylib import rl
from openpilot.starpilot.system.starport import projection_theme as theme
rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
rl.init_window(64, 64, 'mode-badge')
if not rl.is_window_ready():
  sys.exit(77)
mode = sys.argv[1]
drawn = []
wheel = SimpleNamespace(_texture=None, render=lambda content, state: drawn.append('wheel'), close=lambda: None)
if mode == 'real':
  badge = theme.ModeBadge(wheel, Path(theme.__file__).parents[3] / 'selfdrive/assets')
  texture = badge._experimental_texture()
  assert texture is not None and texture.id != 0 and (texture.width, texture.height) == (144, 144), texture
else:
  import tempfile
  badge = theme.ModeBadge(wheel, tempfile.mkdtemp())  # no icons/experimental.png here
  state = SimpleNamespace(experimental_enabled=True, conditional_configured=None, experimental_available=True)
  badge.render(None, state)
  badge.render(None, state)
  assert drawn == ['wheel', 'wheel'], drawn
print('OK')
"""


def _gl_probe(mode):
  """A real raylib window needs its own process (xvfb); the suite's other tests leave GL state behind."""
  import os
  import subprocess
  import sys
  result = subprocess.run([sys.executable, '-c', _GL_PROBE, mode], capture_output=True, text=True, timeout=120, env=os.environ)
  if result.returncode == 77:
    pytest.skip('no GL context')
  assert result.returncode == 0 and 'OK' in result.stdout, result.stdout[-500:] + result.stderr[-1500:]


def test_mode_badge_loads_the_real_experimental_icon_from_the_7_1_0_assets():
  _gl_probe('real')


def test_mode_badge_falls_back_to_the_plain_wheel_when_the_icon_is_missing():
  _gl_probe('missing')


def test_long_labels_never_use_a_font_that_lacks_their_glyphs():
  """7.1.0's Sora-800.fnt holds only the letters of "StarPilot"; 'Alpha Long' drew as '?l??a ?o??' in it."""
  import re
  from pathlib import Path
  from openpilot.starpilot.ui.long_state import LONG_LABELS
  fnt = Path(theme.__file__).parents[2] / 'ui/assets/fonts/Sora-800.fnt'
  brand = {chr(int(m)) for m in re.findall(r'^char id=(\d+)', fnt.read_text(), re.M)}
  assert set('StarPilot') <= brand
  assert any(not set(label) <= brand for label in LONG_LABELS.values())  # the brand font really cannot show them
  drawn = []

  class Recorder(Fonts):
    def measure(self, text, role, size):
      return SimpleNamespace(width=len(text) * 10)

    def draw(self, text, role, *a):
      drawn.append((text, role))
  quiet = SimpleNamespace(alert=SimpleNamespace(size=theme.AlertSize.NONE))
  for label in LONG_LABELS.values():
    theme.draw_long_label(Recorder(), 'BRAND', quiet, label, 1710, 990)
  assert drawn and all(role != 'BRAND' for _, role in drawn)
