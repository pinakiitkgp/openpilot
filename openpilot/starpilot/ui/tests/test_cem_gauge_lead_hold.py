"""The lead badge and the CEM gauge hold a one-frame dropout instead of flipping icons."""
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from openpilot.starpilot.system.starport.projection_onroad import ProjectionOnroad
from openpilot.starpilot.ui import onroad_cem_gauge as cem
from openpilot.starpilot.ui.onroad_cem_gauge import AetherGauge, IndicatorType
from openpilot.starpilot.ui.tests.test_onroad_cem_gauge import state as cem_state


class Clock:
  t = 100.

  def __call__(self):
    return self.t


def _projection(present_box, clock):
  proj = ProjectionOnroad.__new__(ProjectionOnroad)
  one = lambda: NS(present=present_box[0], dRel=20., vRel=-3., aLeadK=-1.)
  sm = type('SM', (), {'__getitem__': lambda self, k: NS(leadOne=one()) if k == 'radarState' else NS(vEgo=15.)})()
  proj.native = NS(ui_state=NS(sm=sm))
  proj._theme = NS(LeadView=lambda *a: a)
  proj._xcp_lead_speed = lambda d: float('nan')
  proj._lead_clock = clock
  return proj


def _frame(**kw):
  return NS(appearance=NS(show_lead_indicator=True), drive_frame=1, **kw)


def test_one_frame_dropout_keeps_the_lead_and_after_a_second_it_goes():
  clock, box = Clock(), [True]
  proj = _projection(box, clock)
  assert proj._lead_badge_shows(_frame()) is True
  box[0] = False
  clock.t += .05
  f = _frame()
  assert proj._lead_badge_shows(f) is True  # dropout inside the hold
  present, lead = proj._held_lead(f)
  assert present and lead is not None and lead[0] == 20.  # last remembered values
  box[0] = True
  clock.t += .05
  assert proj._lead_badge_shows(_frame()) is True
  box[0] = False
  clock.t += 1.01
  assert proj._lead_badge_shows(_frame()) is False
  assert proj._held_lead(_frame()) == (False, None)


def test_hold_is_read_once_per_frame_and_resets_with_drive_or_setting():
  clock, box = Clock(), [True]
  proj = _projection(box, clock)
  proj._lead_badge_shows(_frame())
  box[0] = False
  f = _frame()
  assert proj._lead_badge_shows(f) is True
  clock.t += 5  # same frame object: both callers get the same answer
  assert proj._held_lead(f)[0] is True
  assert proj._lead_badge_shows(replace_drive(_frame(), 2)) is False  # new drive
  box[0] = True
  proj._lead_badge_shows(_frame())
  box[0] = False
  off = NS(appearance=NS(show_lead_indicator=False), drive_frame=1)
  assert proj._lead_badge_shows(off) is False
  assert proj._lead_badge_shows(_frame()) is False  # setting off cleared the hold


def replace_drive(f, n):
  return NS(appearance=f.appearance, drive_frame=n)


def _gauge(clock, badge=True):
  gauge = AetherGauge(Mock())
  gauge.clock = clock
  gauge.lead_badge_active = None if badge is None else (lambda s: badge)
  return gauge


def _render(gauge, sample, cue):
  with patch.object(cem, 'merged_cue', return_value=cue), patch.object(gauge, '_render_unified_road') as draw:
    gauge.render(sample)
  return draw


def test_gauge_stays_aside_through_a_cue_dropout_then_draws_again():
  clock = Clock()
  gauge = _gauge(clock)
  sample = cem_state()
  assert not _render(gauge, sample, 'stopping').called and gauge.merged_cue == 'stopping'
  clock.t += .05
  draw = _render(gauge, sample, None)
  assert not draw.called and gauge.merged_cue == 'stopping'  # held
  assert gauge.merged_cue == 'stopping'
  clock.t += .95
  assert not _render(gauge, sample, None).called  # exactly CUE_HOLD_S still holds
  clock.t += .02
  draw = _render(gauge, sample, None)
  assert draw.called and gauge.merged_cue is None


def test_a_different_cue_replaces_the_held_one_immediately():
  clock = Clock()
  gauge = _gauge(clock)
  sample = cem_state()
  _render(gauge, sample, 'stopping')
  clock.t += .1
  _render(gauge, sample, 'slowing')
  assert gauge.merged_cue == 'slowing'
  clock.t += .1
  _render(gauge, sample, None)
  assert gauge.merged_cue == 'slowing'


def test_cue_hold_covers_data_going_missing_and_needs_the_badge():
  clock = Clock()
  gauge = _gauge(clock)
  _render(gauge, cem_state(), 'stopping')
  clock.t += .1
  gauge.render(cem_state('scene_unavailable'))  # gauge data is None
  assert gauge.merged_cue == 'stopping'
  clock.t += 2
  gauge.render(cem_state('scene_unavailable'))
  assert gauge.merged_cue is None
  _render(gauge, cem_state(), 'stopping')
  gauge.lead_badge_active = lambda s: False  # badge gone: no hold, gauge draws
  clock.t += .1
  assert _render(gauge, cem_state(), None).called and gauge.merged_cue is None


def test_comma_screen_without_a_badge_is_unchanged():
  clock = Clock()
  gauge = _gauge(clock, badge=None)
  assert _render(gauge, cem_state(), 'stopping').called
  assert gauge.merged_cue is None
  clock.t += .1
  assert _render(gauge, cem_state(), None).called


def _render_data(gauge, sample, data):
  with patch.object(cem, 'gauge_data', return_value=data), patch.object(gauge, '_render_unified_road') as draw:
    gauge.render(sample)
  return draw


def test_curve_type_slowing_reading_steps_aside_with_the_badge_and_draws_without_it():
  slowing = cem.AetherGaugeData('SLOWING', color=cem.COLOR_REDUCTION, indicator_type=IndicatorType.ROAD_CURVE, indicator_value=.01)
  gauge = _gauge(Clock())
  draw = _render_data(gauge, cem_state(), slowing)
  assert not draw.called and gauge.merged_cue == 'slowing'
  gauge = _gauge(Clock(), badge=False)
  assert _render_data(gauge, cem_state(), slowing).called and gauge.merged_cue is None
  gauge = _gauge(Clock(), badge=None)
  assert _render_data(gauge, cem_state(), slowing).called and gauge.merged_cue is None  # comma screen unchanged


def test_stopping_text_and_e2e_states_map_whatever_the_indicator_type():
  curve = lambda text: cem.AetherGaugeData(text, indicator_type=IndicatorType.ROAD_CURVE)
  assert cem.merged_cue(cem_state(), curve('STOPPING')) == 'stopping'
  assert cem.merged_cue(replace(cem_state(), e2e_slowdown='Stopping'), curve('X')) == 'stopping'
  assert cem.merged_cue(replace(cem_state(), e2e_slowdown='Slowing'), curve('X')) == 'slowing'
  assert cem.merged_cue(cem_state(), curve('SLOWING')) == 'slowing'
  assert cem.merged_cue(cem_state(), cem.AetherGaugeData('STOP', indicator_type=IndicatorType.STOP_LIGHT)) == 'stopping'


def test_generic_e2e_slowing_reading_from_gauge_data_is_merged():
  sample = replace(cem_state('scene_unavailable'), e2e_slowdown='Slowing')
  data = cem.gauge_data(sample)
  assert data is not None and data.text == 'SLOWING' and data.indicator_type == IndicatorType.ROAD_CURVE
  assert cem.merged_cue(sample, data) == 'slowing'


def test_curve_number_reading_and_boost_still_draw_with_the_badge():
  number = cem.AetherGaugeData('45', unit='mph', indicator_type=IndicatorType.ROAD_CURVE, indicator_value=.01, is_numeric=True)
  gauge = _gauge(Clock())
  assert _render_data(gauge, cem_state(), number).called and gauge.merged_cue is None
  boost = cem.AetherGaugeData('BOOST', indicator_type=IndicatorType.BOOST)
  assert cem.merged_cue(cem_state(), boost) is None  # boost has its own draw path and is never merged
