from types import SimpleNamespace
from unittest.mock import patch

from openpilot.cereal import messaging
from openpilot.selfdrive.car.can_callbacks import can_comm_callbacks
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.pandad import can_list_to_can_capnp


def test_honda_commands_and_identification_use_pandad_clock():
  packets = []
  stamps = []
  card = SimpleNamespace(CP=SimpleNamespace(brand='honda'), learning_stamp_observer=True,
                         _observe_learning_send_stamp=stamps.append, volt_startup_keepalive=lambda: False,
                         gm_startup_keepalive=lambda: False, vehicle_startup=SimpleNamespace(owner=None),
                         ioniq6_long_prearmed=False, pm=SimpleNamespace(send=lambda service, data: packets.append(data)))
  _, send = can_comm_callbacks(None, SimpleNamespace(send=packets.append))
  frames = [(1, b'abc', 0)]
  with patch('time.monotonic', return_value=30.), patch('time.CLOCK_BOOTTIME', 7, create=True), \
       patch('time.clock_gettime_ns', return_value=35_000_000_000):
    send(frames)
    Car.publish_sendcan(card, frames)
    card.learning_stamp_observer = None
    Car.publish_sendcan(card, frames)
    assert messaging.log_from_bytes(can_list_to_can_capnp(frames)).logMonoTime == 30_000_000_000
  assert stamps == [30_000_000_000]
  assert len(packets) == 3
  for packet in packets:
    event = messaging.log_from_bytes(packet)
    assert event.logMonoTime == 35_000_000_000
    assert event.valid and event.sendcan[0].dat == b'abc'
