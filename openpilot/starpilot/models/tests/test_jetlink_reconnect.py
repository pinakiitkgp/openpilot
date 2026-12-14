"""Exercise modeld's USB wait loop with a simulated controller and gadget owner."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from jetlink.comma import gadget
from jetlink.openpilot import link


@pytest.fixture
def bus(monkeypatch):
  usb = SimpleNamespace(now=0., cc=0, pr=None, state='not attached', mode='usb', bounces=[], recover=False,
                        bounce_ok=True)

  def sleep(seconds):
    usb.now += seconds

  def bounce():
    usb.bounces.append((usb.now, usb.cc))
    if not usb.bounce_ok:
      return False
    if usb.recover and usb.cc:
      usb.state = 'configured'
    return True

  clock = SimpleNamespace(monotonic=lambda: usb.now, sleep=sleep)
  monkeypatch.setattr(gadget, 'time', clock)
  monkeypatch.setattr(link, 'time', clock)
  monkeypatch.setattr(gadget, 'link_kind', lambda mode=None: usb.mode)
  monkeypatch.setattr(gadget, 'cc_orientation', lambda: usb.cc)
  monkeypatch.setattr(gadget, 'power_role', lambda: usb.pr)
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


def test_onroad_port_hold_persists_across_power_loss_and_reboot(monkeypatch):
  from jetlink.comma import port

  state = SimpleNamespace(role='none', data=None, attached=False, commands=[])
  monkeypatch.setattr(port, 'power_role', lambda: state.role)
  monkeypatch.setattr(port, 'data_role', lambda: state.data)
  monkeypatch.setattr(port, 'chestnut_attached', lambda ids: False)
  monkeypatch.setattr(gadget, 'host_attached', lambda: state.attached)
  monkeypatch.setattr(gadget, 'read', lambda path: '')
  monkeypatch.setattr(port, 'run_script', lambda cmd: state.commands.append(cmd) or True)

  p = port.Port(frozenset())
  p.update(now=0.0, configured=True, offroad=False)
  assert state.commands == ['off']

  # Host loses power on USB-C and its dead-battery Rd puts the comma into source/dfp.
  state.role, state.data = 'source', 'dfp'
  p.update(now=1.0, configured=False, offroad=False)
  p.update(now=1.0 + port.SWAP_AFTER, configured=False, offroad=False)
  assert p.held
  assert state.commands == ['off', 'hold']

  # Comma drops source and waits 90 s while the Jetson is off or rebooting: hold stays active onroad.
  state.role, state.data = 'none', None
  p.update(now=5.0, configured=False, offroad=False)
  p.update(now=95.0, configured=False, offroad=False)
  assert p.held
  assert state.commands == ['off', 'hold']

  # Power returns and the Jetson attaches as USB-C host (comma is sink/ufp).
  state.role, state.data = 'sink', 'ufp'
  p.update(now=96.0, configured=False, offroad=False)
  assert p.held and not p.settled

  # After parking with an empty port, the hold releases after RELEASE_AFTER so a Chestnut can enumerate.
  state.role, state.data = 'none', None
  p.update(now=100.0, configured=False, offroad=True)
  assert p.held
  p.update(now=100.0 + port.RELEASE_AFTER, configured=False, offroad=True)
  assert not p.held
  assert state.commands == ['off', 'hold', 'off']


def test_offroad_settled_host_rejudges_onroad_transition(monkeypatch):
  from jetlink.comma import port

  state = SimpleNamespace(role='source', data='dfp', commands=[])
  monkeypatch.setattr(port, 'power_role', lambda: state.role)
  monkeypatch.setattr(port, 'data_role', lambda: state.data)
  monkeypatch.setattr(port, 'chestnut_attached', lambda ids: False)
  monkeypatch.setattr(gadget, 'host_attached', lambda: False)
  monkeypatch.setattr(gadget, 'read', lambda path: '')
  monkeypatch.setattr(port, 'run_script', lambda cmd: state.commands.append(cmd) or True)

  p = port.Port(frozenset())
  p.update(now=0.0, configured=False, offroad=True)
  p.update(now=port.SWAP_AFTER, configured=False, offroad=True)
  assert p.held
  state.role, state.data = 'none', None
  p.update(now=4.0, configured=False, offroad=True)
  p.update(now=4.0 + port.RELEASE_AFTER, configured=False, offroad=True)
  assert not p.held and p.settled

  # Reattaches as source/dfp offroad; once the drive starts, onroad re-judges and holds sink.
  state.role, state.data = 'source', 'dfp'
  p.update(now=10.0, configured=False, offroad=True)
  assert not p.held
  p.update(now=20.0, configured=False, offroad=False)
  p.update(now=20.0 + port.SWAP_AFTER, configured=False, offroad=False)
  assert p.held
  assert state.commands == ['off', 'hold', 'off', 'hold']


def test_host_present_rebind_skips_source_role_and_retries_after_cooldown(bus):
  drop(bus)
  # While the comma itself is acting as USB-C source, cc==1 is not a host to rebind for.
  bus.cc, bus.pr, bus.state = 1, 'source', 'not attached'
  with pytest.raises(TimeoutError):
    link.connect_patiently(bus.link)
  assert not bus.bounces

  # Once the port is sink and the host is booting (powered/not attached), allow another rebind after cooldown.
  bus.pr, bus.state = 'sink', 'powered'
  with pytest.raises(TimeoutError):
    link.connect_patiently(bus.link)
  assert len(bus.bounces) == 1

  # Simulate next attempt after cooldown (e.g., after a 60-100 s Jetson boot).
  bus.now += gadget.HOST_RECOVERY_COOLDOWN
  bus.recover = True
  link.connect_patiently(bus.link)
  assert len(bus.bounces) == 2 and bus.state == 'configured'


def test_refused_bounce_does_not_spend_recovery_budget(bus):
  drop(bus)
  bus.cc, bus.bounce_ok = 1, False
  with pytest.raises(TimeoutError):
    link.connect_patiently(bus.link)
  assert len(bus.bounces) == 1
  bus.bounce_ok, bus.recover = True, True
  link.connect_patiently(bus.link)
  assert len(bus.bounces) == 2 and bus.state == 'configured'


def test_stale_open_client_closed_when_host_detached(bus):
  client = drop(bus)
  client.dead = False
  client.t.ep_out = 7
  reopened = bus.link.open()
  assert reopened is not client
  assert client.dead


def test_loan_bounce_closes_dead_socket(bus, monkeypatch):
  from jetlink.comma import lending

  conn = Mock()
  conn.sendall.side_effect = BrokenPipeError('owner gone')
  loan = lending.Loan(conn, bytearray(), '/unused', 'test-udc')
  bus.link.loan = loan
  first = bus.link.open()
  assert not loan.bounce()
  assert loan.closed
  conn.shutdown.assert_called_once()

  # Next open() must discard the client bound to the closed loan and borrow a fresh loan.
  fresh_loan = Mock(cable=False, closed=False, mount='/unused', udc='test-udc', bounce=lambda: True)
  monkeypatch.setattr(lending, 'borrow', lambda name, timeout: fresh_loan)
  reopened = bus.link.open()
  assert reopened is not first
  assert bus.link.loan is fresh_loan


def test_offroad_to_onroad_leaves_active_sink_timers_untouched(monkeypatch):
  from jetlink.comma import port

  state = SimpleNamespace(role='sink', data='ufp')
  monkeypatch.setattr(port, 'power_role', lambda: state.role)
  monkeypatch.setattr(port, 'data_role', lambda: state.data)
  monkeypatch.setattr(gadget, 'host_attached', lambda: False)
  monkeypatch.setattr(gadget, 'read', lambda path: '')
  monkeypatch.setattr(port, 'run_script', lambda cmd: True)

  p = port.Port(frozenset())
  p.update(now=10.0, configured=True, offroad=True)
  assert p.roles_since == 10.0
  p.update(now=25.0, configured=True, offroad=False)
  assert p.roles_since == 10.0


def test_offroad_to_onroad_during_release_gap_rejudges_port(monkeypatch):
  from jetlink.comma import port

  state = SimpleNamespace(role='source', data='dfp', commands=[])
  monkeypatch.setattr(port, 'power_role', lambda: state.role)
  monkeypatch.setattr(port, 'data_role', lambda: state.data)
  monkeypatch.setattr(port, 'chestnut_attached', lambda ids: False)
  monkeypatch.setattr(gadget, 'host_attached', lambda: False)
  monkeypatch.setattr(gadget, 'read', lambda path: '')
  monkeypatch.setattr(port, 'run_script', lambda cmd: state.commands.append(cmd) or True)

  p = port.Port(frozenset())
  p.update(now=0.0, configured=False, offroad=True)
  p.update(now=port.SWAP_AFTER, configured=False, offroad=True)
  state.role, state.data = 'none', None
  p.update(now=4.0, configured=False, offroad=True)
  p.update(now=4.0 + port.RELEASE_AFTER, configured=False, offroad=True)
  assert not p.held and p.settled

  # Drive starts during the brief disconnect gap right after _release() before Rd reattaches.
  p.update(now=9.2, configured=False, offroad=False)
  assert not p.settled
  state.role, state.data = 'source', 'dfp'
  p.update(now=9.4, configured=False, offroad=False)
  p.update(now=9.4 + port.SWAP_AFTER, configured=False, offroad=False)
  assert p.held
  assert state.commands == ['off', 'hold', 'off', 'hold']


def test_cold_start_recovers_when_host_present_stuck_before_enumeration(bus):
  # Driving started before any Jetlink handshake; host is present as sink but UDC never started enumeration.
  bus.cc, bus.pr, bus.state, bus.recover = 1, 'sink', 'not attached', True
  client = link.connect_patiently(bus.link)
  assert not client.dead
  assert bus.state == 'configured'
  assert len(bus.bounces) == 1


def test_joining_swaps_to_big_model_while_in_control():
  from jetlink.openpilot import joining

  small = SimpleNamespace(chestnut=False, lat_delay=0.1, PLANPLUS_CONTROL=1.0,
                          run=lambda bufs, tfms, inputs, after=None: {'src': 'small'})
  big_client = Mock(dead=False)
  big_model = SimpleNamespace(chestnut=True, lat_delay=0.1, PLANPLUS_CONTROL=1.0, behind=None, held=False,
                              client=big_client, spec=SimpleNamespace(sha256='a' * 64, checkpoint=None),
                              run=lambda bufs, tfms, inputs, after=None: {'src': 'big'},
                              close=Mock())
  state = joining.JoiningModelState(
    small,
    connect=lambda stop=None: (big_client, big_model.spec),
    build=lambda client, spec: big_model,
    progress=Mock(),
    log=Mock(),
    in_control=lambda: True,
  )
  try:
    with state._lock:
      state._available = True
      state._joined = (big_client, big_model.spec)
    # First SMALL_WARMUP_FRAMES run on small to warm it up, then swaps even with in_control=True.
    for _ in range(joining.SMALL_WARMUP_FRAMES):
      assert state.run({}, {}, {}) == {'src': 'small'}
    assert state.run({}, {}, {}) == {'src': 'big'}
    assert state.chestnut is True
  finally:
    state.close()


def test_engaged_swap_in_does_not_add_no_entry_event():
  from pathlib import Path

  helpers_path = Path(__file__).resolve().parents[4] / 'openpilot/selfdrive/selfdrived/helpers.py'
  source = helpers_path.read_text()
  assert 'if swap.no_entry and not in_control:' in source
