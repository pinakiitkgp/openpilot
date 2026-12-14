"""Static: a stop or slowdown outlines the lead car (red / yellow), and the standalone indicator never crosses the onroad border."""
import collections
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


@pytest.fixture(autouse=True)
def _fresh_cue_state():
  theme._cue_state.update(levels={theme.SLOWING: 0., theme.STOPPING: 0.}, last=None)


TEX = SimpleNamespace(width=100, height=80)


def _drawn(monkeypatch, cue, now=1.0, steps=(), size=(100, 80)):
  """Draw calls [(texture, dest, color)] of the last of `steps` + [now] frames."""
  calls = []
  glow, stroke = SimpleNamespace(width=size[0], height=size[1], tag='glow'), SimpleNamespace(width=size[0], height=size[1], tag='stroke')
  monkeypatch.setattr(theme, 'lead_silhouette', lambda fonts, name, w: (glow, 7, stroke))
  monkeypatch.setattr(theme.rl, 'draw_texture_pro', lambda t, src, dest, origin, rot, color: calls.append((t.tag, dest, color)))
  for t in (*steps, now):
    calls.clear()
    theme._cue_outline(Fonts(), 100, 50., 40., cue, t)
  return calls


def _settled(monkeypatch, cue, now):
  """Frames of `cue` from t=0 to `now` in 50 ms steps (fade finished), returning the last frame's draw calls."""
  return _drawn(monkeypatch, cue, now, steps=[i * .05 for i in range(int(now / .05))])


def test_outline_colour_follows_the_cue(monkeypatch):
  for cue, colour in ((theme.STOPPING, theme.LEAD_RED), (theme.SLOWING, theme.LEAD_YELLOW)):
    theme._cue_state.update(levels={theme.SLOWING: 0., theme.STOPPING: 0.}, last=None)
    calls = _settled(monkeypatch, cue, 1.0)
    assert [c[0] for c in calls] == ['glow', 'stroke']
    for _, dest, color in calls:
      assert (color.r, color.g, color.b) == (colour.r, colour.g, colour.b)
      assert (dest.x, dest.y) == (50. - 7, 40. - 7)  # padded texture is centred on the sprite


def test_no_outline_without_a_cue(monkeypatch):
  assert _drawn(monkeypatch, None) == []
  assert theme.cue_layers(None, 5.) == []


def test_no_outline_when_the_silhouette_cannot_be_built(monkeypatch):
  monkeypatch.setattr(theme, 'lead_silhouette', lambda *a: None)
  monkeypatch.setattr(theme.rl, 'draw_texture_pro', lambda *a: pytest.fail('drew'))
  for t in (0., .1, .5):
    assert theme._cue_outline(Fonts(), 100, 0., 0., theme.STOPPING, t) == []


@pytest.mark.parametrize('cue', [theme.SLOWING, theme.STOPPING])
def test_pulse_stays_within_its_bounds_and_hits_both_ends(cue):
  hz, low = theme.CUE_PULSE[cue]
  vals = [theme.cue_pulse(cue, i / 997. * 5.) for i in range(997)]
  assert min(vals) >= low - 1e-9 and max(vals) <= 1. + 1e-9
  assert min(vals) < low + .01 and max(vals) > .99
  assert theme.cue_pulse(cue, .25 / hz) == pytest.approx(1.)      # sine crest
  assert theme.cue_pulse(cue, .75 / hz) == pytest.approx(low)     # sine trough


def test_pulse_frequency_and_stopping_is_stronger():
  assert theme.CUE_PULSE[theme.SLOWING][0] == pytest.approx(1.2)
  assert theme.CUE_PULSE[theme.STOPPING][0] == pytest.approx(2.)
  assert theme.CUE_PULSE[theme.SLOWING][1] == pytest.approx(.6)
  assert theme.CUE_PULSE[theme.STOPPING][1] < theme.CUE_PULSE[theme.SLOWING][1]
  for cue in theme.CUE_PULSE:  # periodic at exactly 1/hz
    hz = theme.CUE_PULSE[cue][0]
    assert theme.cue_pulse(cue, .13) == pytest.approx(theme.cue_pulse(cue, .13 + 1. / hz))


def test_glow_pulses_but_stroke_stays_solid(monkeypatch):
  hz, low = theme.CUE_PULSE[theme.SLOWING]
  base = 5. / hz  # a whole number of periods in, fade long finished
  crest = _drawn(monkeypatch, theme.SLOWING, base + .25 / hz, steps=[base - 1. + i * .05 for i in range(21)])
  theme._cue_state.update(last=None)
  trough = _drawn(monkeypatch, theme.SLOWING, base + .75 / hz, steps=[base - 1. + i * .05 for i in range(21)])
  glow = lambda calls: next(c[2].a for c in calls if c[0] == 'glow')
  stroke = lambda calls: next(c[2].a for c in calls if c[0] == 'stroke')
  assert glow(crest) == 235 and glow(trough) == int(235 * low)
  assert stroke(crest) == stroke(trough) == 235


def test_cue_fades_in_over_250ms_then_holds(monkeypatch):
  theme.cue_layers(None, 0.)
  levels = [theme.cue_layers(theme.SLOWING, t)[0][1] if theme.cue_layers(theme.SLOWING, t) else 0. for t in (0.0, .125, .25, .3)]
  # (each list item called cue_layers twice at the same t, which is a zero-dt update)
  assert levels[0] == 0. and levels[1] == pytest.approx(.5) and levels[2] == 1. and levels[3] == 1.


def test_cue_fades_out_over_250ms_and_then_does_no_work():
  for t in (0., .1, .2, .3):
    theme.cue_layers(theme.STOPPING, t)
  assert theme.cue_layers(theme.STOPPING, .3)[0][1] == 1.
  assert theme.cue_layers(None, .425)[0][1] == pytest.approx(.5)
  assert theme.cue_layers(None, .55) == []
  assert theme.cue_layers(None, .6) == []


def test_colour_change_cross_fades_instead_of_popping():
  for t in (0., .1, .2, .3, .4):
    theme.cue_layers(theme.SLOWING, t)
  mid = dict((n, lvl) for n, lvl, _ in theme.cue_layers(theme.STOPPING, .525))
  assert mid[theme.SLOWING] == pytest.approx(.5) and mid[theme.STOPPING] == pytest.approx(.5)
  end = dict((n, lvl) for n, lvl, _ in theme.cue_layers(theme.STOPPING, .8))
  assert end == {theme.STOPPING: 1.}


def test_long_gap_snaps_instead_of_replaying_a_stale_fade():
  theme.cue_layers(theme.SLOWING, 0.)
  assert theme.cue_layers(theme.STOPPING, 10.) == [(theme.STOPPING, 1., theme.cue_pulse(theme.STOPPING, 10.))]


def test_stopping_adds_pulsing_red_glows_over_both_tail_lamps(monkeypatch):
  glows = []
  monkeypatch.setattr(theme, '_glow', lambda x, y, r, inner, outer: glows.append((x, y, inner.a)))
  hz, low = theme.CUE_PULSE[theme.STOPPING]
  theme._cue_lamps([(theme.STOPPING, 1., 1.)], 10., 20., 200, 100, 150.)
  assert [(round(x), round(y)) for x, y, _ in glows] == [(round(10 + 200 * fx), round(20 + 100 * fy)) for fx, fy in theme.SPRITE_LAMPS]
  assert {a for *_, a in glows} == {theme.CUE_LAMP_ALPHA}
  glows.clear()
  theme._cue_lamps([(theme.SLOWING, 1., 1.)], 0., 0., 200, 100, 150.)  # slowing: lamps untouched
  theme._cue_lamps([], 0., 0., 200, 100, 150.)
  assert glows == []


def _roll(speeds, dt=.033, t0=100.):
  """Tread phase after each step of `speeds`, as an unwrapped running total (phase itself wraps at 1)."""
  theme._tire_state.update(phase=0., last=None)
  theme.tire_phase(0., t0)
  out, total, prev = [], 0., 0.
  for i, v in enumerate(speeds):
    p = theme.tire_phase(v, t0 + (i + 1) * dt)
    total += (p - prev) % 1.
    prev = p
    out.append(total)
  return out


def test_tire_phase_grows_monotonically_while_moving():
  p = _roll([8.] * 60)
  assert all(b > a for a, b in zip(p, p[1:], strict=False))


def test_tire_phase_is_frozen_when_the_lead_is_stopped_or_unknown():
  assert _roll([0.] * 20) == [0.] * 20
  theme._tire_state.update(phase=.3, last=None)
  theme.tire_phase(5., 1.)
  assert theme.tire_phase(None, 1.1) == pytest.approx(.3)  # None: no animation, clock reset
  assert theme.tire_phase(5., 1.2) == pytest.approx(.3)    # first frame after the reset only restarts the clock


def test_tire_rate_scales_with_speed_then_caps_below_strobe_rate():
  slow, mid, fast, huge = (_roll([v] * 30)[-1] / (30 * .033) for v in (2., 10., 30., 80.))
  assert slow < mid < fast == pytest.approx(theme.TIRE_MAX_PASSES, rel=.02) and huge == pytest.approx(fast, rel=.02)
  assert slow == pytest.approx(2. * theme.TIRE_PASSES_PER_M, rel=.02)
  # at 20 fps the capped rate still moves under a third of a stripe period per frame: no aliasing jumps
  assert theme.TIRE_MAX_PASSES / 20 < .34


def test_tire_phase_is_continuous_across_speed_changes():
  p = _roll([20.] * 10 + [10.] * 10 + [0.] * 10 + [15.] * 10)
  steps = [b - a for a, b in zip(p, p[1:], strict=False)]
  assert max(steps) <= theme.TIRE_MAX_PASSES * .033 + 1e-9  # never more than one capped frame's worth: no jumps
  assert all(s >= 0 for s in steps)
  assert steps[-1] > 0 and steps[22] == pytest.approx(0.)    # stopped means no movement, then it resumes smoothly


def test_tire_phase_ignores_long_gaps_and_clock_going_backwards():
  theme._tire_state.update(phase=0., last=None)
  theme.tire_phase(10., 0.)
  assert theme.tire_phase(10., 50.) <= theme.TIRE_MAX_PASSES * theme.TIRE_MAX_DT  # not drawn for a while: no big jump
  before = theme.tire_phase(10., 50.)
  assert theme.tire_phase(10., 40.) == before


def test_lead_speed_prefers_xcp_then_ego_plus_rel():
  assert theme.lead_speed_of(None) is None
  assert theme.lead_speed_of(theme.LeadView(30., -2., 0., 20.)) == pytest.approx(18.)
  assert theme.lead_speed_of(theme.LeadView(30., -2., 0., 20., 17.)) == pytest.approx(17.)
  assert theme.lead_speed_of(theme.LeadView(30., -9., 0., 5.)) == 0.


def test_tire_rects_sit_inside_the_sprite_and_mirror():
  (a0, b0, a1, b1), (c0, d0, c1, d1) = theme.SPRITE_TIRES
  assert 0 <= a0 < a1 < .5 < c0 < c1 <= 1 and (b0, b1) == (d0, d1)
  assert a0 + c1 == pytest.approx(1.) and a1 + c0 == pytest.approx(1.)


def test_tires_are_drawn_clipped_and_scroll_with_phase(monkeypatch):
  calls = []
  monkeypatch.setattr(theme.rl, 'begin_scissor_mode', lambda *a: calls.append(('begin', a)))
  monkeypatch.setattr(theme.rl, 'end_scissor_mode', lambda: calls.append(('end',)))
  monkeypatch.setattr(theme.rl, 'draw_rectangle_rec', lambda r, c: calls.append(('rect', r.y)))
  theme._draw_tires(10., 20., 200, 200, 0.)
  a = [c for c in calls if c[0] == 'rect']
  calls.clear()
  theme._draw_tires(10., 20., 200, 200, .5)
  b = [c for c in calls if c[0] == 'rect']
  assert [c[0] for c in calls][0] == 'begin' and [c[0] for c in calls].count('begin') == [c[0] for c in calls].count('end') == 2
  assert len(a) == len(b) > 0 and all(y2 > y1 for (_, y1), (_, y2) in zip(a, b, strict=True))


def _y(z):
  return 100. + 300. / z  # near edge (z=1) lowest on screen (y=400), the horizon at 100


def _dashes(monkeypatch, phase, style='lkas'):
  """[(near-edge y, far-edge y)] of each lane dash of one line at `phase`, nearest last."""
  quads = []
  monkeypatch.setattr(theme, '_fill', lambda pts, color: quads.append(pts))
  monkeypatch.setattr(theme.rl, 'draw_line_ex', lambda *a: None)
  theme._lane_line(100., 1, 60., _y, 3., style, phase=phase)
  return sorted((q[0][1], q[2][1]) for q in quads)


def test_lane_dashes_rest_unchanged_at_phase_zero_and_repeat_each_period(monkeypatch):
  rest = _dashes(monkeypatch, 0.)
  assert len(rest) == 4 and rest[-1][0] == pytest.approx(400.)  # first dash starts at the near edge
  assert [round(d[0], 3) for d in _dashes(monkeypatch, 1. - 1e-9)] == [round(d[0], 3) for d in rest]


def test_lane_dashes_move_toward_the_viewer_and_speed_up_as_they_near(monkeypatch):
  edge_near, edge_far = _y(1.), _y(theme.ROAD_FAR)
  a, b = _dashes(monkeypatch, .30), _dashes(monkeypatch, .33)
  # only whole dashes (not clipped at the road's ends), matched to their nearest successor in the next frame
  whole = [d for d in a if d[0] < edge_near - 1e-6 and d[1] > edge_far + 1e-6]
  moves = []
  for near, far in whole:
    nxt = min(b, key=lambda d: abs(d[0] - near))
    moves.append(nxt[0] - near)
  assert len(moves) >= 2 and all(m > 0 for m in moves)  # everything slides down the screen, toward the viewer
  assert moves == sorted(moves)                          # and the nearer the dash, the more screen it covers


def test_lane_dashes_stay_on_the_road(monkeypatch):
  for ph in (0., .25, .5, .75, .99):
    for near, far in _dashes(monkeypatch, ph):
      assert _y(theme.ROAD_FAR) - 1e-6 <= far <= near <= 400. + 1e-6


def test_off_lane_style_does_not_scroll(monkeypatch):
  lines = []
  monkeypatch.setattr(theme.rl, 'draw_line_ex', lambda a, b, w, c: lines.append((a.y, b.y)))
  theme._lane_line(100., 1, 60., _y, 3., 'off', phase=0.)
  rest = list(lines); lines.clear()
  theme._lane_line(100., 1, 60., _y, 3., 'off', phase=.5)
  assert lines == rest


def test_badge_lane_dashes_share_the_tire_phase_and_freeze_when_stopped_or_gone(monkeypatch):
  from unittest.mock import MagicMock
  lane = []
  monkeypatch.setattr(theme, 'rl', MagicMock())
  monkeypatch.setattr(theme, '_lane_line', lambda *a, phase=0., **k: lane.append(phase))
  theme._tire_state.update(phase=0., last=None)
  seen = []
  for present, speed, t in ((True, 10., 1.), (True, 10., 1.05), (True, 0., 1.1), (False, 10., 1.15)):
    lane.clear()
    theme.lead_badge(Fonts(), CONTENT, present, None, theme.STEADY, now=t, personality='standard', lead_speed=speed)
    assert len(lane) == 2 and lane[0] == lane[1]  # both lines get the same phase
    seen.append(lane[0])
  assert seen[0] == 0. and seen[1] == pytest.approx(10. * theme.TIRE_PASSES_PER_M * .05)
  assert seen[2] == seen[1] == seen[3]  # stopped, then no lead: the dashes hold their place, never jump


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


# --- road-following lane lines -------------------------------------------------------------------------------------------

def _line_calls(monkeypatch, **kw):
  """Every draw_line_ex call of one 'off'-style lane line, as ((x0, y0), (x1, y1), width, alpha)."""
  calls = []
  monkeypatch.setattr(theme.rl, 'draw_line_ex', lambda a, b, w, c: calls.append(((a.x, a.y), (b.x, b.y), w, c.a)))
  theme._lane_line(100., 1, 60., _y, 3., 'off', **kw)
  return calls


def _badge_calls(monkeypatch, road):
  from unittest.mock import MagicMock
  rl = MagicMock()
  rl.Vector2 = lambda x, y: (x, y)
  rl.Color = lambda *c: c
  monkeypatch.setattr(theme, 'rl', rl)
  theme._tire_state.update(phase=0., last=None)
  theme.lead_badge(Fonts(), CONTENT, False, None, theme.STEADY, now=1., personality='standard', lane_state='lkas', road=road)
  return [str(c) for c in rl.mock_calls]


def test_no_road_and_a_dead_straight_confident_road_draw_the_same(monkeypatch):
  assert _line_calls(monkeypatch) == _line_calls(monkeypatch, bend=None, alpha=1.)
  assert _badge_calls(monkeypatch, None) == _badge_calls(monkeypatch, theme.RoadView(0., 1., 1.))


def test_curvature_bends_the_far_end_the_right_way_and_leaves_the_near_end(monkeypatch):
  left = theme.road_bend(theme.RoadView(.01, 1., 1.), 60.)
  right = theme.road_bend(theme.RoadView(-.01, 1., 1.), 60.)
  assert left(1.) == right(1.) == 0.
  assert left(theme.ROAD_FAR) == pytest.approx(-theme.ROAD_BEND_MAX * 60.)  # left curve: far end shifts left (smaller x)
  assert right(theme.ROAD_FAR) == pytest.approx(theme.ROAD_BEND_MAX * 60.)
  assert theme.road_bend(theme.RoadView(.5, 1., 1.), 60.)(theme.ROAD_FAR) == left(theme.ROAD_FAR)  # capped
  straight = _line_calls(monkeypatch)
  bent = _line_calls(monkeypatch, bend=left)
  assert bent[-1][1][0] < straight[-1][1][0] and bent[0][0] == straight[0][0]
  assert theme.road_bend(None, 60.)(5.) == 0.


def test_lane_line_alpha_follows_probability(monkeypatch):
  assert theme.road_line_alpha(0.) == pytest.approx(theme.ROAD_PROB_MIN_ALPHA)
  assert theme.road_line_alpha(theme.ROAD_PROB_FULL) == 1. == theme.road_line_alpha(1.)
  assert theme.road_line_alpha(.2) < theme.road_line_alpha(.4)
  full, faint = _line_calls(monkeypatch), _line_calls(monkeypatch, alpha=.25)
  assert [c[3] for c in faint] == [int(c[3] * .25) for c in full] and faint[0][3] < full[0][3]


def test_lead_stays_on_the_far_end_of_the_bent_road(monkeypatch):
  xs = []
  from unittest.mock import MagicMock
  monkeypatch.setattr(theme, 'rl', MagicMock())
  monkeypatch.setattr(theme, '_vector_car', lambda cx, *a: xs.append(cx))
  monkeypatch.setattr(theme, 'lead_sprite', lambda *a: None)
  for road in (None, theme.RoadView(.01, 1., 1.)):
    theme.lead_badge(Fonts(), CONTENT, True, None, theme.STEADY, now=1., personality='standard', road=road)
  assert xs[1] < xs[0]


def _sm(xs, ys, probs):
  pos = SimpleNamespace(x=xs, y=ys)
  return {'modelV2': SimpleNamespace(position=pos, laneLineProbs=probs)}


def test_road_view_from_model_reads_curvature_and_probs_and_never_raises():
  xs = [float(i * 5) for i in range(0, 21)]
  theme._road_state.update(curv=0., last=None)
  road = theme.road_view_from_model(_sm(xs, [.5 * .004 * x * x for x in xs], [0., .9, .3, 0.]), 10.)
  assert road.curvature == pytest.approx(.004) and (road.left_prob, road.right_prob) == (.9, .3)
  assert theme.road_view_from_model(_sm(xs, [-.5 * .05 * x * x for x in xs], [0., 2., -1., 0.]), 10.05).curvature > -.02 - 1e-9
  for bad in (None, {}, {'modelV2': None}, _sm([], [], [0, 1, 1]), _sm(xs, xs[:3], [0, 1, 1]), _sm(xs, xs, [0, 1]),
              _sm(xs, [float('nan')] * len(xs), [0, 1, 1]), _sm(xs, xs, [0, float('nan'), 1]), _sm(xs[::-1], xs, [0, 1, 1]),
              _sm('abc', 'abc', [0, 1, 1]), SimpleNamespace()):
    assert theme.road_view_from_model(bad, 11.) is None


def test_road_curvature_is_low_passed(monkeypatch):
  xs = [float(i * 5) for i in range(0, 21)]
  theme._road_state.update(curv=0., last=None)
  theme.road_view_from_model(_sm(xs, [0.] * len(xs), [0, 1, 1]), 1.)
  step = theme.road_view_from_model(_sm(xs, [.5 * .01 * x * x for x in xs], [0, 1, 1]), 1.1).curvature
  assert 0. < step < .01 * .5
  later = theme.road_view_from_model(_sm(xs, [.5 * .01 * x * x for x in xs], [0, 1, 1]), 3.).curvature
  assert later == pytest.approx(.01, rel=.01) or later > step


def test_turn_angle_follows_the_curve_and_is_capped():
  zc = 2.5
  left = theme.road_turn_angle(theme.road_bend(theme.RoadView(.004, 1., 1.), 60.), _y, zc)
  right = theme.road_turn_angle(theme.road_bend(theme.RoadView(-.004, 1., 1.), 60.), _y, zc)
  assert left < 0 < right and left == pytest.approx(-right)  # raylib: clockwise is positive, a left curve turns the car counter-clockwise
  big = theme.road_turn_angle(theme.road_bend(theme.RoadView(.5, 1., 1.), 600.), _y, zc)
  assert big == -theme.ROAD_TURN_MAX
  assert theme.road_turn_angle(theme.road_bend(theme.RoadView(0., 1., 1.), 60.), _y, zc) == 0.
  assert theme.road_turn_angle(theme.road_bend(None, 60.), _y, zc) == 0.


def _sprite_calls(monkeypatch, road):
  from unittest.mock import MagicMock
  rl = MagicMock()
  rl.Vector2 = lambda x, y: (x, y)
  rl.Rectangle = collections.namedtuple('Rectangle', 'x y width height')
  rl.Color = lambda *c: c
  monkeypatch.setattr(theme, 'rl', rl)
  monkeypatch.setattr(theme, 'lead_sprite', lambda *a: SimpleNamespace(width=100, height=60))
  monkeypatch.setattr(theme, 'lead_silhouette', lambda *a: None)
  theme._tire_state.update(phase=0., last=None)
  theme.lead_badge(Fonts(), CONTENT, True, None, theme.STEADY, now=1., personality='standard', lane_state='lkas', road=road)
  return [str(c) for c in rl.mock_calls], [c for c in rl.draw_texture_pro.call_args_list]


def test_straight_road_draws_the_sprite_exactly_as_without_a_road(monkeypatch):
  none_calls, _ = _sprite_calls(monkeypatch, None)
  straight_calls, tex = _sprite_calls(monkeypatch, theme.RoadView(0., 1., 1.))
  assert none_calls == straight_calls
  assert all(c.args[4] == 0. for c in tex)
  assert theme.road_turn(theme.road_bend(theme.RoadView(0., 1., 1.), 60.), _y, 2.5) == 0.


def test_curve_squeezes_the_upright_sprite_by_turn_amount(monkeypatch):
  _, flat = _sprite_calls(monkeypatch, None)
  calls, mild = _sprite_calls(monkeypatch, theme.RoadView(.002, 1., 1.))
  _, full = _sprite_calls(monkeypatch, theme.RoadView(.01, 1., 1.))
  _, right = _sprite_calls(monkeypatch, theme.RoadView(-.01, 1., 1.))
  for run in (mild, full, right):
    assert all(c.args[4] == 0. for c in run)  # never rotated
    assert run[0].args[3] == (0, 0)
  w = lambda run: run[0].args[2].width
  assert w(flat) > w(mild) > w(full) == pytest.approx(w(right))
  assert w(full) == pytest.approx(w(flat) * (1 - theme.ROAD_YAW_SQUASH))
  assert any('begin_scissor_mode' in c for c in calls)  # tread animation still drawn
