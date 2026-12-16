from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

from openpilot.starpilot.models.catalog import BUNDLED_CURRENT
from openpilot.starpilot.models.jetlink_status import JetlinkStatus
from openpilot.starpilot.models.status import ModelVariant
from openpilot.starpilot.ui import onroad_jetlink
from openpilot.starpilot.ui.onroad_customization import default_document
from openpilot.starpilot.ui.onroad_jetlink import (
  ACCENT, GRAY, GREEN, ORANGE, TEXT, JetlinkStatusWidget, abbreviate_model_name, big_model_card, gpu_inputs,
  local_model_names, scroll_offset,
)
from openpilot.starpilot.ui.onroad_jetlink_layer import NativeJetlinkLayer
from openpilot.starpilot.ui.presentation import FontRole, TextSize


def test_native_jetlink_polls_only_while_its_widget_is_showing_onroad():
  with patch('openpilot.starpilot.ui.onroad_jetlink_layer.gui_app') as app, \
       patch('openpilot.starpilot.ui.onroad_jetlink_layer.JetlinkStatusFeed') as feed:
    widget, ui = Mock(), NS(started=True, chestnut_state=NS(value=None), sm={'deviceState': NS(chestnutPresent=False)})
    layer = NativeJetlinkLayer(widget, ui)
    state = NS(customization=default_document())
    app.add_render_prepare.assert_called_once_with(layer.prepare, layer.close)
    layer.render(state)
    layer.prepare()
    widget.render.assert_not_called()  # Off by default.
    feed.return_value.set_enabled.assert_called_with(False)
    state.customization['layouts']['large']['jetlink_status']['enabled'] = True
    layer.render(state)
    assert widget.status is feed.return_value.snapshot.return_value
    assert (widget.gpu, widget.chestnut) == (None, False)  # nothing tracks the GPU on this fake UIState
    widget.render.assert_called_once_with(state)
    layer.prepare()
    feed.return_value.set_enabled.assert_called_with(True)
    layer.prepare()  # No render request: the page is hidden.
    feed.return_value.set_enabled.assert_called_with(False)
    layer.render(state)
    ui.started = False
    layer.prepare()
    feed.return_value.set_enabled.assert_called_with(False)
    layer.close()
    app.remove_render_prepare.assert_called_once_with(layer.prepare)
    feed.return_value.close.assert_called_once()


@pytest.mark.parametrize('jetlink,gpu,chestnut,expected', [
  (JetlinkStatus(), None, False, ('Small model', '', GREEN, None)),
  (JetlinkStatus(), 'disconnected', False, ('Small model', '', GREEN, None)),
  (JetlinkStatus('Computer', 'active', 24.6), 'active', False, ('Big model', 'Jetlink', GREEN, 24.6)),
  (JetlinkStatus('Computer', 'ready', offer=True), 'loading', False, ('Small model', 'Re-engage to switch', ACCENT, None)),
  (JetlinkStatus('Computer', 'ready', offer=True), 'failed', False, ('Small model', 'Re-engage to switch', ORANGE, None)),
  (JetlinkStatus('Computer', 'connecting'), 'failed', False, ('Small model', 'Fell back', ORANGE, None)),
  (JetlinkStatus('Computer', 'ready'), None, False, ('Small model', 'Jetlink ready', ACCENT, None)),
  (JetlinkStatus('Computer', 'connected', building=True), 'loading', False, ('Small model', 'Jetlink building', ACCENT, None)),
  (JetlinkStatus('Computer', 'disconnected'), 'failed', False, ('Small model', 'Jetlink offline', GRAY, None)),
  (JetlinkStatus(state='unavailable'), 'failed', False, ('Small model', 'Jetlink error', ORANGE, None)),
  (JetlinkStatus(), 'active', True, ('Big model', 'Chestnut', GREEN, None)),
  (JetlinkStatus(), 'failed', True, ('Small model', 'Fell back', ORANGE, None)),
  (JetlinkStatus(), 'loading', True, ('Small model', 'Chestnut loading', ACCENT, None)),
])
def test_big_model_card_says_which_model_drives_in_a_few_words(jetlink, gpu, chestnut, expected):
  assert tuple(big_model_card(jetlink, gpu, chestnut)) == expected


def test_gpu_inputs_read_uistate():
  ui = NS(chestnut_state=NS(value='active'), sm={'deviceState': NS(chestnutPresent=True)})
  assert gpu_inputs(ui) == ('active', True)
  with pytest.raises(AttributeError):
    gpu_inputs(NS())

  proj_ui = NS(
    projection_read_only=True,
    chestnut_state=NS(value='disconnected'),
    sm={'deviceState': NS(chestnutPresent=True)},
    _update_chestnut_state=lambda: setattr(proj_ui, 'chestnut_state', NS(value='active')),
  )
  assert gpu_inputs(proj_ui) == ('active', True)


@pytest.mark.parametrize('raw,expected', [
  ('Regret Driven Framework V4 👀📡', 'RDF V4'),
  ('Terrific Super Fantastic Do Over 👀📡', 'TSF Do Over'),
  ('Vegetarian-Filet-O-Fish 👀📡', 'V-Filet-O-Fish'),
  ('Cinque v3 (September 17, 2026)', 'Cinque v3'),
  ('Cinque v3 Model', 'Cinque v3'),
  ('Springbock / #39490 Fairy Tale 2', 'Springbock / Fairy Tale 2'),
  ('Model #2', 'Model #2'),
  ('Regret Driven Framework V4 / Cinque v3', 'RDF V4 / Cinque v3'),
  ('Alpha · Beta — Gamma', 'Alpha - Beta - Gamma'),
])
def test_abbreviate_model_name_strips_noise_and_shortens_long_series(raw, expected):
  assert abbreviate_model_name(raw) == expected


def test_big_model_card_uses_abbreviated_model_names_and_tier():
  active_jl = big_model_card(
    JetlinkStatus('Computer', 'active', 24.6, model='Cinque v3 (September 17, 2026)'),
    'active',
    False,
    small='Regret Driven Framework V4 👀📡',
    big='ResFit',
  )
  assert (active_jl.title, active_jl.detail, active_jl.tier) == ('Cinque v3', 'Jetlink', 'BIG')

  active_cn = big_model_card(
    JetlinkStatus(),
    'active',
    True,
    small='Regret Driven Framework V4 👀📡',
    big='ResFit Model',
  )
  assert (active_cn.title, active_cn.detail, active_cn.tier) == ('ResFit', 'Chestnut', 'BIG')

  fallback = big_model_card(
    JetlinkStatus('Computer', 'connecting'),
    'failed',
    False,
    small='Regret Driven Framework V4 👀📡',
    big='Cinque v3',
  )
  assert (fallback.title, fallback.detail, fallback.tier) == ('RDF V4', 'Fell back', 'SMALL')


def test_local_model_names_reads_live_receipts_and_caches():
  entries = {'tr16223': NS(name='TR16'), 'cinquev3': NS(name='Cinque v3'), BUNDLED_CURRENT: NS(name='Cheddar')}
  pair = NS(pid=123, process_start_ticks=456, loaded_mono_ns=1, lateral_id='tr16223', longitudinal_id='cinquev3')
  onroad_jetlink._model_cache = None
  with patch.object(onroad_jetlink, 'model_entries', return_value=entries), \
       patch.object(onroad_jetlink, 'read_pair_receipt', return_value=pair), \
       patch.object(onroad_jetlink, 'process_start_ticks', return_value=456):
    assert local_model_names(now=10.0) == ('TR16 / Cinque v3', 'TR16 / Cinque v3')
  with patch.object(onroad_jetlink, 'read_pair_receipt', side_effect=AssertionError('should use cache')):
    assert local_model_names(now=10.5) == ('TR16 / Cinque v3', 'TR16 / Cinque v3')

  for variant, expected in ((ModelVariant.SMALL, ('Cheddar', '')), (ModelVariant.CHESTNUT, ('', ''))):
    onroad_jetlink._model_cache = None
    load = NS(pid=123, process_start_ticks=456, loaded_mono_ns=1, model_id=BUNDLED_CURRENT, variant=variant)
    with patch.object(onroad_jetlink, 'model_entries', return_value=entries), \
         patch.object(onroad_jetlink, 'read_pair_receipt', return_value=None), \
         patch.object(onroad_jetlink, 'read_receipt', return_value=load), \
         patch.object(onroad_jetlink, 'process_start_ticks', return_value=456):
      assert local_model_names(now=20.0) == expected
  onroad_jetlink._model_cache = None


@pytest.mark.parametrize('ticks', [0, 789])
def test_local_model_names_reject_stale_process_receipts(ticks):
  load = NS(pid=123, process_start_ticks=456, loaded_mono_ns=1, model_id='tr16223', variant=ModelVariant.SMALL)
  pair = NS(pid=123, process_start_ticks=456, loaded_mono_ns=1, lateral_id='tr16223', longitudinal_id='tr16223')
  onroad_jetlink._model_cache = None
  with patch.object(onroad_jetlink, 'model_entries', return_value={'tr16223': NS(name='TR16')}), \
       patch.object(onroad_jetlink, 'read_pair_receipt', return_value=pair), \
       patch.object(onroad_jetlink, 'read_receipt', return_value=load), \
       patch.object(onroad_jetlink, 'process_start_ticks', return_value=ticks):
    assert local_model_names(now=30.0) == ('', '')
  onroad_jetlink._model_cache = None


def test_local_model_names_unavailable_does_not_guess_from_preferences():
  onroad_jetlink._model_cache = None
  with patch.object(onroad_jetlink, 'read_pair_receipt', return_value=None), \
       patch.object(onroad_jetlink, 'read_receipt', return_value=None):
    assert local_model_names(now=30.0) == ('', '')
  onroad_jetlink._model_cache = None
  with patch.object(onroad_jetlink, 'model_entries', side_effect=OSError('unavailable')):
    assert local_model_names(now=30.0) == ('', '')
  onroad_jetlink._model_cache = None


def _fake_fonts():
  def measure(text, role, size):
    return TextSize(len(text) * size * 0.55, size * 1.242)
  fonts = Mock()
  fonts.measure.side_effect = measure
  return fonts


def _enabled_state():
  doc = default_document()
  doc['layouts']['large']['jetlink_status']['enabled'] = True
  return NS(customization=doc, alert=NS(size='none'))


def test_widget_renders_option4_eyebrow_latency_and_scrolls_long_model_names():
  clock = [100.0]
  fonts = _fake_fonts()
  widget = JetlinkStatusWidget(fonts, ticks=lambda: clock[0], models=lambda: ('RDF V4', 'Cinque v3'))
  widget.status = JetlinkStatus('Computer', 'active', 43.8, model='Cinque v3')
  widget.gpu = 'active'
  state = _enabled_state()

  with patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded'), \
       patch.object(onroad_jetlink.rl, 'draw_circle_v') as circles, \
       patch.object(onroad_jetlink.clip, 'begin_scissor_mode') as begin_scissor, \
       patch.object(onroad_jetlink.clip, 'end_scissor_mode') as end_scissor:
    widget.render(state)

  # Two circles: status dot (7.5) and eyebrow separator dot (2.8)
  assert [c.args[1] for c in circles.call_args_list] == [7.5, 2.8]
  begin_scissor.assert_not_called()
  end_scissor.assert_not_called()
  drawn = [(c.args[0], c.args[1], c.args[2], round(c.args[3], 1), c.args[5]) for c in fonts.draw.call_args_list]
  assert any(t == 'BIG' and sz == 20 for t, _, sz, _, _ in drawn)
  assert any(t == 'JETLINK' for t, _, _, _, _ in drawn)
  assert any(t == '43.8' and col is ORANGE for t, _, _, _, col in drawn)
  assert any(t == 'Cinque v3' and sz == 28 and col is TEXT for t, _, sz, _, col in drawn)

  # Long model name (> 356px) pauses then scrolls horizontally inside a scissor clip.
  fonts.draw.reset_mock()
  long_name = 'Watermelon Indigo v10 / Cinque Divergence Mask'
  widget.status = JetlinkStatus('Computer', 'active', 24.6, model=long_name)
  with patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded'), \
       patch.object(onroad_jetlink.rl, 'draw_circle_v'), \
       patch.object(onroad_jetlink.clip, 'begin_scissor_mode') as begin_scissor, \
       patch.object(onroad_jetlink.clip, 'end_scissor_mode') as end_scissor:
    widget.render(state)
    clock[0] = 103.0  # 1s past the 2s pause -> scrolled 40px left
    fonts.draw.reset_mock()
    widget.render(state)
    placed_x = state.customization['layouts']['large']['jetlink_status']['x'] + 32
    title_draws = [c.args for c in fonts.draw.call_args_list if c.args[0] == long_name]
    assert len(title_draws) == 1
    assert title_draws[0][3] == pytest.approx(placed_x - 40.0)

    clock[0] = 113.0  # 11s past the 2s pause -> repeat copy enters the 356px clip
    fonts.draw.reset_mock()
    widget.render(state)

  begin_scissor.assert_called()
  end_scissor.assert_called()
  title_draws = [c.args for c in fonts.draw.call_args_list if c.args[0] == long_name]
  assert len(title_draws) == 2
  expected_offset = scroll_offset(fonts.measure(long_name, FontRole.SEMI_BOLD, 28).width, 420 - 64, 13.0)
  assert expected_offset == pytest.approx(440.0)
  assert title_draws[0][3] == pytest.approx(placed_x - expected_offset)
  assert title_draws[1][3] > title_draws[0][3]


def test_widget_shows_driving_model_only_when_jetlink_and_chestnut_are_off():
  fonts = _fake_fonts()
  widget = JetlinkStatusWidget(fonts, models=lambda: ('RDF V4', ''))
  state = _enabled_state()

  card = big_model_card(JetlinkStatus(), None, False, small='Regret Driven Framework V4 👀📡')
  assert (card.title, card.detail, card.tier, card.dot is GREEN) == ('RDF V4', '', 'SMALL', True)

  with patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded'), \
       patch.object(onroad_jetlink.rl, 'draw_circle_v') as circles:
    widget.render(state)

  # Single status circle (no separator bullet) and 'DRIVING MODEL' eyebrow
  assert len(circles.call_args_list) == 1
  assert circles.call_args_list[0].args[1] == 7.5
  assert circles.call_args_list[0].args[2] is GREEN
  drawn = [(c.args[0], c.args[2], c.args[5]) for c in fonts.draw.call_args_list]
  assert ('DRIVING MODEL', 20, onroad_jetlink.MUTED) in drawn
  assert ('RDF V4', 28, TEXT) in drawn


@pytest.mark.parametrize('model,expected', [
  ((False, 'Polaris Vega 2'), ['SMALL', 'Polaris Vega 2']),
  ((True, '#39490 Fairy Tale 2'), ['BIG', 'Fairy Tale 2']),
  ((True, '#39490'), ['BIG']),
  ((True, 'Light Speed 2 (November 04, 2026)'), ['BIG', 'Light Speed 2']),
  ((True, ''), ['BIG']),
  ((False, 'NovaSpark'), ['SMALL', 'NovaSpark']),
])
def test_compact_model_label(model, expected):
  from openpilot.starpilot.ui.onroad_state import OnroadState, SpeedLimitObservation
  state = OnroadState(True, True, 15., 80., SpeedLimitObservation(), running_model=model)
  fonts = _fake_fonts()
  fonts.vertical_ink.return_value = (1, 13)
  with patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded') as pill:
    onroad_jetlink.render_compact_model(fonts, state)
    assert [call.args[0] for call in fonts.draw.call_args_list] == expected
    assert fonts.draw.call_args_list[0].args[2] == 14
    if model[1] == 'NovaSpark':
      assert fonts.draw.call_args_list[1].args[2] == 16
    bounds = pill.call_args.args[0]
    assert 146 < bounds.x and bounds.x + bounds.width < 320 and bounds.y == 12


def test_compact_model_moves_for_custom_widgets_and_yields_to_alerts():
  from dataclasses import replace
  from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert, OnroadState, SpeedLimitObservation
  state = OnroadState(True, True, 15., 80., SpeedLimitObservation(), running_model=(True, 'Light Speed 2'))
  fonts = _fake_fonts()
  fonts.vertical_ink.return_value = (1, 13)
  with patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded') as pill:
    onroad_jetlink.render_compact_model(fonts, replace(state, alert=OnroadAlert(size=AlertSize.SMALL)))
    onroad_jetlink.render_compact_model(fonts, replace(state, reversing=True))
    pill.assert_not_called()
    fog = state.customization['layouts']['compact']['rear_fog']
    fog.update(enabled=True, x=220, y=0)
    onroad_jetlink.render_compact_model(fonts, replace(state, ford_rear_fog_on=True))
    assert pill.call_args.args[0].y == 48
    state.customization['layouts']['compact']['speed_limit'].update(enabled=True, x=220, y=48)
    onroad_jetlink.render_compact_model(fonts, replace(state, ford_rear_fog_on=True))
    pill.assert_called_once()


@pytest.mark.parametrize('phase,port,model,gpu,usb', [
  ('active', 'connected', (True, 'Light Speed 2'), GREEN, GREEN),
  ('active', 'connected', (False, 'NovaSpark'), ORANGE, GREEN),
  ('active', 'connected', None, ORANGE, GREEN),
  ('ready', 'connected', (False, 'NovaSpark'), ACCENT, GREEN),
  ('connecting', 'connected', (False, 'NovaSpark'), ACCENT, GREEN),
  ('disconnected', 'device', (False, 'NovaSpark'), GRAY, ACCENT),
  ('disconnected', None, None, GRAY, GRAY),
  ('unavailable', None, (True, ''), ORANGE, GRAY),
])
def test_compact_jetlink_shows_gpu_and_usb_independently(phase, port, model, gpu, usb):
  from openpilot.starpilot.ui.onroad_state import OnroadState, SpeedLimitObservation
  state = OnroadState(True, True, 15., 80., SpeedLimitObservation(), running_model=model,
                      jetlink=JetlinkStatus('Computer', phase, port=port))
  fonts = _fake_fonts()
  fonts.vertical_ink.return_value = (1, 13)
  with patch('openpilot.system.ui.lib.application.gui_app.texture', side_effect=lambda path, w, h: NS(path=path, width=w, height=h)), \
       patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded') as pill, \
       patch.object(onroad_jetlink.rl, 'draw_texture_ex') as draw:
    onroad_jetlink.render_compact_model(fonts, state)
    assert [(c.args[0].path, c.args[-1]) for c in draw.call_args_list] == [
      ('icons_mici/chestnut.png', gpu), ('icons_mici/usb.png', usb)]
    icons = pill.call_args_list[0].args[0]
    torque = state.customization['layouts']['compact']['torque_bar']
    width, _ = onroad_jetlink.widget_size(state.customization, onroad_jetlink.Profile.COMPACT, 'torque_bar')
    center = torque['x'] + width / 2
    assert icons.x + icons.width / 2 == center
    gpu_draw, usb_draw = draw.call_args_list
    assert gpu_draw.args[1].x + gpu_draw.args[0].width == center - 3
    assert usb_draw.args[1].x == center + 3
    assert icons.y + icons.height == 240 - 12
    if model:
      assert pill.call_args_list[1].args[0].y == 12


def test_compact_jetlink_yields_to_prompts_alerts_and_custom_widgets():
  from dataclasses import replace
  from openpilot.starpilot.ui.onroad_state import AlertSize, OnroadAlert, OnroadState, SpeedLimitObservation
  state = OnroadState(True, True, 15., 80., SpeedLimitObservation(), running_model=(True, 'Light Speed 2'),
                      jetlink=JetlinkStatus('Computer', 'active', port='connected'))
  fonts = _fake_fonts()
  fonts.vertical_ink.return_value = (1, 13)
  with patch.object(onroad_jetlink, '_compact_link_icons') as icons, patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded'):
    for blocked in (replace(state, alert=OnroadAlert(size=AlertSize.SMALL)), replace(state, quick_select_open=True),
                    replace(state, slc_prompt_open=True), replace(state, reversing=True), replace(state, jetlink=None)):
      onroad_jetlink.render_compact_model(fonts, blocked)
    state.customization['layouts']['compact']['speed_limit'].update(enabled=True, x=220, y=100)
    onroad_jetlink.render_compact_model(fonts, state)
    icons.assert_not_called()


@pytest.mark.parametrize('demand', [0., .5, -.75, 1.])
@pytest.mark.parametrize('shift', [0, -24, 30])
def test_compact_jetlink_clears_visible_torque_arc(demand, shift):
  from openpilot.starpilot.ui.onroad_state import OnroadState, SpeedLimitObservation
  from openpilot.starpilot.ui.onroad_torque import TorqueBarWidget
  from openpilot.starpilot.ui.tests.test_onroad_torque_draw import record_gpu
  state = OnroadState(True, True, 15., 80., SpeedLimitObservation(), lateral_active=True, torque_utilization=demand,
                      jetlink=JetlinkStatus('Computer', 'active', port='connected'))
  state.customization['layouts']['compact']['torque_bar']['x'] += shift
  bar = TorqueBarWidget()
  with patch.object(bar._torque_filter, 'update', return_value=demand), record_gpu() as gpu:
    bar.render(onroad_jetlink.rl.Rectangle(0, 0, 476, 240), state, 536)
  _, cy, radius, half = gpu.frames[0].uniforms['geometry']
  dot_x = gpu.frames[0].uniforms['dotGeometry'][0]
  with patch('openpilot.system.ui.lib.application.gui_app.texture', side_effect=lambda path, w, h: NS(width=w - 1)), \
       patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded') as pill, \
       patch.object(onroad_jetlink.rl, 'draw_texture_ex') as draw:
    onroad_jetlink.render_compact_model(_fake_fonts(), state, torque_top=bar.visible_top)
    gpu_draw, usb_draw = draw.call_args_list
    gpu_right = gpu_draw.args[1].x + gpu_draw.args[0].width
    assert (gpu_right + usb_draw.args[1].x) / 2 == dot_x
    y = pill.call_args.args[0].y
    gap = cy - radius - half - (y + onroad_jetlink.COMPACT_MODEL_HEIGHT)
    assert 4 <= gap < 5


@pytest.mark.parametrize('show_name', [False, True])
@pytest.mark.parametrize('show_icons', [False, True])
def test_compact_model_and_link_visibility_are_independent(show_name, show_icons):
  from openpilot.starpilot.ui.onroad_state import OnroadState, SpeedLimitObservation
  state = OnroadState(True, True, 15., 80., SpeedLimitObservation(), running_model=(True, 'Light Speed 2'),
                      jetlink=JetlinkStatus('Computer', 'active', port='connected'))
  state.customization.update(showDrivingModelName=show_name, showJetlinkIcons=show_icons)
  fonts = _fake_fonts()
  fonts.vertical_ink.return_value = (1, 13)
  with patch.object(onroad_jetlink, '_compact_link_icons') as icons, patch.object(onroad_jetlink.rl, 'draw_rectangle_rounded'):
    onroad_jetlink.render_compact_model(fonts, state)
  assert [c.args[0] for c in fonts.draw.call_args_list] == (['BIG', 'Light Speed 2'] if show_name else [])
  assert icons.called is show_icons
  if show_icons:
    assert icons.call_args.args[:2] == (state.jetlink, True)
