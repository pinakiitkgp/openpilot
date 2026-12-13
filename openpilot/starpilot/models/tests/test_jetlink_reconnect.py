"""Exercise modeld's USB wait loop with a simulated controller and gadget owner."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from jetlink.comma import gadget
from jetlink.openpilot import link


@pytest.fixture
def bus(monkeypatch):
  usb = SimpleNamespace(now=0., cc=0, state='not attached', mode='usb', bounces=[], recover=False)

  def sleep(seconds):
    usb.now += seconds

  def bounce():
    usb.bounces.append((usb.now, usb.cc))
    if usb.recover and usb.cc:
      usb.state = 'configured'
    return True

  clock = SimpleNamespace(monotonic=lambda: usb.now, sleep=sleep)
  monkeypatch.setattr(gadget, 'time', clock)
  monkeypatch.setattr(link, 'time', clock)
  monkeypatch.setattr(gadget, 'link_kind', lambda mode=None: usb.mode)
  monkeypatch.setattr(gadget, 'cc_orientation', lambda: usb.cc)
  monkeypatch.setattr(gadget, 'udc_state', lambda: usb.state)
  loan = Mock(cable=False, closed=False, mount='/unused', udc='test-udc', bounce=bounce)
  usb.link = link.Link(Mock())
  usb.link.loan = loan
  yield usb
  usb.link.close()


def drop(bus):
  bus.state = 'configured'
  client = link.connect_patiently(bus.link)
  bus.link.note_server({'device': 'Orin-sm87'})
  client.close()
  bus.state = 'not attached'
  return client


def test_recover_returning_host_stuck_before_enumeration(bus):
  old = drop(bus)
  bus.cc, bus.recover = 1, True
  client = link.connect_patiently(bus.link)
  assert client is not old and not client.dead
  assert bus.state == 'configured'
  assert len(bus.bounces) == 1
  assert gadget.STALLED_ENUMERATION <= bus.now < link.CONNECT_TIMEOUT


def test_absent_host_rearms_once_without_claiming_ready(bus):
  drop(bus)
  for _ in range(5):
    with pytest.raises(TimeoutError):
      link.connect_patiently(bus.link)
  assert [cc for _, cc in bus.bounces] == [0]
  bus.cc, bus.recover = 2, True
  link.connect_patiently(bus.link)
  assert [cc for _, cc in bus.bounces] == [0, 2]
  drop(bus)
  link.connect_patiently(bus.link)
  assert [cc for _, cc in bus.bounces] == [0, 2, 2]


def test_no_rebind_during_initial_boot_or_normal_return(bus):
  with pytest.raises(TimeoutError):
    link.connect_patiently(bus.link)
  drop(bus)
  bus.state = 'configured'
  link.connect_patiently(bus.link)
  assert not bus.bounces


@pytest.mark.parametrize('state,cc', [('not attached', None), ('suspended', 1), (None, 0)])
def test_unknown_or_suspended_port_is_left_alone(bus, state, cc):
  drop(bus)
  bus.state, bus.cc = state, cc
  with pytest.raises(TimeoutError):
    link.connect_patiently(bus.link)
  assert not bus.bounces


def test_half_enumerated_still_recovers(bus):
  bus.cc, bus.recover, bus.state = 1, True, 'addressed'
  link.connect_patiently(bus.link)
  assert len(bus.bounces) == 1


def test_shutdown_cancels_the_pending_rebind(bus):
  drop(bus)
  with pytest.raises(InterruptedError):
    link.connect_patiently(bus.link, should_stop=lambda: bus.now >= gadget.STALLED_ENUMERATION)
  assert not bus.bounces


def test_no_rebind_when_host_returns_before_reset(bus, monkeypatch):
  drop(bus)
  def state():
    if bus.now >= gadget.STALLED_ENUMERATION:
      return 'configured'
    return 'not attached'
  monkeypatch.setattr(gadget, 'udc_state', state)
  link.connect_patiently(bus.link)
  assert not bus.bounces


def test_iphone_transport_is_untouched(bus):
  bus.mode = 'cable'
  assert gadget.wait_for_host(45., bounce=bus.link.loan.bounce, recovery=set())
  assert not bus.bounces and bus.now == 0.


def test_failed_owner_rebind_reopens_on_the_owner_thread(monkeypatch):
  from jetlink.comma.owner import Owner

  owner = Owner([], settings=Mock(), chestnut_ids=frozenset())
  failed = Mock(bound_udc=None, lendable=False)
  failed.rebind.side_effect = OSError('controller busy')
  failed.release_endpoints.return_value = False
  owner.transport = failed
  monkeypatch.setattr(owner, 'publish', Mock())
  monkeypatch.setattr(owner, 'ensure_gadget', Mock(return_value=True))
  monkeypatch.setattr(owner, 'open_link', Mock())
  assert not owner.bounce_gadget()
  failed.close.assert_not_called()
  owner.hold(False)
  failed.close.assert_called_once()
  owner.open_link.assert_called_once()
