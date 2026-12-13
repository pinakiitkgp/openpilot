"""Static: the shared-ui symbols the car screen's owner look adds (lane style, wheel box, lead filter, now-playing card)."""
from types import SimpleNamespace

import pytest

from openpilot.starpilot.ui.long_state import badge_state, lane_style, lane_style_from_sm


@pytest.mark.parametrize('lateral, long_on, override, expected', [
  (True, True, False, 'lkas'), (True, False, False, 'lkas'), (False, True, False, 'acc'), (False, False, False, 'off'),
  (True, True, True, 'override'), (False, True, True, 'override'), (False, False, True, 'off')])
def test_lane_style(lateral, long_on, override, expected):
  assert lane_style(lateral, long_on, override) == expected


def test_lane_style_from_sm_reads_the_live_messages_and_fails_closed():
  cc = SimpleNamespace(latActive=True, longActive=False)
  cs = SimpleNamespace(cruiseState=SimpleNamespace(enabled=True), steeringPressed=False)
  cp = SimpleNamespace(openpilotLongitudinalControl=False)
  assert lane_style_from_sm({'carControl': cc, 'carState': cs}, cp) == 'lkas'
  cs.steeringPressed = True
  assert lane_style_from_sm({'carControl': cc, 'carState': cs}, cp) == 'override'
  assert lane_style_from_sm({}, cp) == 'off'
  assert badge_state(True, False) == (True, False)


def test_wheel_box_follows_the_classic_wheel_placement():
  from openpilot.starpilot.ui.onroad_customization import default_document, offset, widget_size
  from openpilot.starpilot.ui.onroad_large_widgets import wheel_box
  document = default_document()
  state = SimpleNamespace(customization=document)
  content = SimpleNamespace(x=40., y=30., width=1860., height=1000.)
  box = wheel_box(content, state)
  dx, dy = offset(document, 'large', 'steering_wheel')
  size, _ = widget_size(document, 'large', 'steering_wheel')
  assert (box.x, box.y, box.width, box.height) == (40. + 1860 - 146 - 96 + dx, 30. + 45 + dy, size, size)


def test_owner_now_playing_card_is_its_own_module_and_the_shared_one_is_untouched():
  from openpilot.starpilot.ui import onroad_now_playing as shared, onroad_now_playing_card as card
  assert card.NOW_PLAYING_SIZE == (580, 264)
  assert card.NowPlayingWidget is not shared.NowPlayingWidget
  placed = {'enabled': True, 'x': 100, 'y': 200, 'collapse': False, 'size': 'small'}
  rect, buttons = card.card_layout(placed, {'status': 'playing'}, 1860)
  assert (rect.width, rect.height) == (580, 264) and set(buttons) == set(card.CONTROLS)


def test_lead_display_filter_lives_in_ui_and_projection_onroad_re_exports_it():
  from openpilot.starpilot.system.starport import projection_onroad
  from openpilot.starpilot.ui import lead_display_filter
  assert projection_onroad.LeadDisplayFilter is lead_display_filter.LeadDisplayFilter


def test_default_card_is_centred_on_canvas_and_clear_of_the_map():
  from openpilot.starpilot.system.starport.projection_layout import default_layout_for_viewport, placement_size, layout_metadata_for_viewport
  from openpilot.starpilot.ui import onroad_now_playing_card as card
  for canvas in ((1920, 1080), (1860, 1080), (2560, 1440), (2880, 1080)):
    document = default_layout_for_viewport(canvas)
    placed = document['widgets']['now_playing']
    meta = layout_metadata_for_viewport(canvas)['widgets']['now_playing']
    assert placement_size('now_playing', meta, placed) == card.NOW_PLAYING_SIZE  # the editor box is the drawn rect
    rect, _ = card.card_layout(placed, {'status': 'playing'}, canvas[0], canvas)
    assert (rect.x, rect.y, rect.width, rect.height) == (placed['x'], placed['y'], *card.NOW_PLAYING_SIZE)
    assert abs(rect.x + rect.width / 2 - canvas[0] / 2) <= 1, (canvas, rect.x)  # horizontally centred
    assert rect.x >= 0 and rect.y >= 0 and rect.x + rect.width <= canvas[0] and rect.y + rect.height <= canvas[1], (canvas, rect)
    nav = document['widgets']['nav_map']  # off by default, but where it lands when the owner turns it on
    apart = nav['x'] >= rect.x + rect.width or nav['x'] + nav['width'] <= rect.x or nav['y'] >= rect.y + rect.height or nav['y'] + nav['height'] <= rect.y
    assert apart, (canvas, rect.x, rect.y, nav)


def test_card_slot_dragged_off_canvas_is_pulled_back_in():
  from openpilot.starpilot.ui import onroad_now_playing_card as card
  rect = card.card_rect({'x': 1800, 'y': 1000}, (1920, 1080))
  assert (rect.x + rect.width, rect.y + rect.height) == (1920, 1080)


def test_default_starport_layout_has_no_torque_bar_or_personality_car_and_the_lead_badge_on():
  from openpilot.starpilot.system.starport.projection_layout import default_layout_for_viewport, projection_appearance
  from openpilot.starpilot.ui.onroad_customization import default_document
  from openpilot.starpilot.ui.onroad_state import OnroadAppearance
  document = default_layout_for_viewport((1920, 1080))
  assert document['widgets']['torque_bar']['enabled'] is False
  assert document['widgets']['following_distance']['enabled'] is False  # upstream's green car over grey bars
  assert document['leadIndicator'] is True
  assert projection_appearance(OnroadAppearance(), document).show_lead_indicator is True  # the LEAD badge draws
  comma = default_document()
  assert comma['layouts']['large']['torque_bar']['enabled'] is True and comma['layouts']['large']['following_distance']['enabled'] is True
