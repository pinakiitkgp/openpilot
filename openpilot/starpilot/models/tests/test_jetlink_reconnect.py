"""Exercise modeld's USB wait loop with a simulated controller and gadget owner."""
import os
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


def test_port_hold_persists_across_power_loss_and_reboot_until_disabled(monkeypatch):
  from jetlink.comma import port

  state = SimpleNamespace(role='none', data=None, attached=False, commands=[])
  monkeypatch.setattr(port, 'power_role', lambda: state.role)
  monkeypatch.setattr(port, 'data_role', lambda: state.data)
  monkeypatch.setattr(port, 'chestnut_attached', lambda ids: False)
  monkeypatch.setattr(gadget, 'host_attached', lambda: state.attached)
  monkeypatch.setattr(gadget, 'read', lambda path: '')
  monkeypatch.setattr(port, 'run_script', lambda cmd: state.commands.append(cmd) or True)

  from jetlink.comma.owner import Owner
  from openpilot.starpilot.models.jetlink_adapter import adapter
  p = Owner([], settings=SimpleNamespace(keys=adapter().keys), chestnut_ids=frozenset()).port
  p.update(now=0.0, configured=True)
  assert state.commands == ['off']

  # Host loses power on USB-C and its dead-battery Rd puts the comma into source/dfp.
  state.role, state.data = 'source', 'dfp'
  p.update(now=1.0, configured=False)
  p.update(now=1.0 + port.SWAP_AFTER, configured=False)
  assert p.held
  assert state.commands == ['off', 'hold']

  # Comma drops source and waits 90 s while the Jetson is off or rebooting: hold stays active.
  state.role, state.data = 'none', None
  p.update(now=5.0, configured=False)
  p.update(now=95.0, configured=False)
  assert p.held
  assert state.commands == ['off', 'hold']

  # Power returns and the Jetson attaches as USB-C host (comma is sink/ufp).
  state.role, state.data = 'sink', 'ufp'
  p.update(now=96.0, configured=False)
  assert p.held and not p.settled

  # Even if the host powers off again, the hold remains active until Jetlink is disabled (port.off()).
  state.role, state.data = 'none', None
  p.update(now=100.0, configured=False)
  p.update(now=200.0, configured=False)
  assert p.held
  assert state.commands == ['off', 'hold']

  p.off()
  assert not p.held
  assert state.commands == ['off', 'hold', 'off']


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
  r_fd, w_fd = os.pipe()
  client.t.ep_out = r_fd
  try:
    reopened = bus.link.open()
    assert reopened is not client
    assert client.dead
    assert client.t.ep_out == -1
  finally:
    if client.t.ep_out == r_fd:
      os.close(r_fd)
    os.close(w_fd)


def test_connect_patiently_reopens_immediately_when_bounce_closes_loan(bus, monkeypatch):
  from jetlink.comma import lending

  conn = Mock()
  conn.sendall.side_effect = BrokenPipeError('owner gone')
  loan = lending.Loan(conn, bytearray(), '/unused', 'test-udc')
  bus.link.loan = loan
  bus.cc, bus.pr, bus.state = 1, 'sink', 'not attached'

  def fresh_bounce():
    bus.bounces.append((bus.now, bus.cc))
    bus.state = 'configured'
    return True

  fresh_loan = Mock(cable=False, closed=False, mount='/unused', udc='test-udc', bounce=fresh_bounce)
  monkeypatch.setattr(lending, 'borrow', lambda name, timeout: fresh_loan)

  client = link.connect_patiently(bus.link)
  assert bus.link.loan is fresh_loan
  assert bus.state == 'configured'
  assert not client.dead
  assert bus.now < link.CONNECT_TIMEOUT


def test_provisioning_wait_for_jetson_recovers_stalled_host(bus, monkeypatch):
  from jetlink.openpilot import provision

  run = provision.ProvisioningRun(SimpleNamespace(log=Mock(), settings=SimpleNamespace(mode=lambda: 'usb')))
  run.client = Mock(rebind=bus.link.loan.bounce)

  # Unplugged while parked: host-absent recovery does not fire when cc == 0.
  bus.cc, bus.state, bus.recover = 0, 'not attached', True
  assert run.wait_for_jetson() is False
  assert not bus.bounces

  # Host present on CC while parked: recovers after STALLED_ENUMERATION within PROVISION_WAKE_TIMEOUT.
  bus.cc, bus.pr, bus.state, bus.recover = 1, 'sink', 'not attached', True
  # Exercise the actual entry point so it cannot accidentally use the shorter shutdown timeout.
  monkeypatch.setattr(gadget, 'pending_shutdown', lambda: None)
  run.parts.warps = SimpleNamespace(built=lambda: True)
  run.has_work = lambda: True
  run.open_link = lambda: True
  run.provision = Mock(return_value=True)
  assert run.run() is True
  run.provision.assert_called_once()
  assert len(bus.bounces) == 1
  assert bus.state == 'configured'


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


def test_cold_start_recovers_when_host_present_stuck_before_enumeration(bus):
  # Driving started before any Jetlink handshake; host is present as sink but UDC never started enumeration.
  bus.cc, bus.pr, bus.state, bus.recover = 1, 'sink', 'not attached', True
  client = link.connect_patiently(bus.link)
  assert not client.dead
  assert bus.state == 'configured'
  assert len(bus.bounces) == 1


def test_joining_swaps_falls_back_and_rejoins_while_in_control(monkeypatch, tmp_path):
  from threading import Event

  from jetlink.openpilot import ahead, joining, warp
  from openpilot.starpilot.models.jetlink_adapter import adapter

  ready = Event()
  reset = Mock()
  small = SimpleNamespace(chestnut=False, lat_delay=0.1, run=Mock(return_value='small'))
  spec = SimpleNamespace(model_hw=(128, 256), sha256='a' * 64, checkpoint=None)
  clients = [Mock(dead=False), Mock(dead=False)]
  remote = Mock(side_effect=['big', ConnectionError('USB disconnected'), 'rejoined'])

  def build(client, spec, *args, **kwargs):
    return SimpleNamespace(chestnut=True, lat_delay=0.1, behind=None, held=False, trips=None,
                           client=client, spec=spec, run=remote, close=client.close)

  parts = Mock(op=adapter())
  parts.settings.mode.return_value = 'usb'
  parts.spec.load.return_value = spec
  parts.progress.report.side_effect = lambda *a, **kw: ready.set() if kw.get('code') == 'ready_waiting_window' else None
  monkeypatch.setattr(parts.op, 'in_control', lambda: True)
  monkeypatch.setattr(parts.op, 'model_face', Mock())
  monkeypatch.setattr(parts.op, 'small_reset', lambda small: reset)
  monkeypatch.setattr(parts.op, 'model_warp', lambda *args: None)
  monkeypatch.setattr(warp, 'Warp', Mock())
  monkeypatch.setattr(ahead, 'prepare', lambda *args: None)
  monkeypatch.setattr(gadget, 'MODELD', str(tmp_path / 'modeld'))
  monkeypatch.setattr(link, 'present_early', Mock())
  monkeypatch.setattr(link, 'open_link', Mock(side_effect=[(c, spec) for c in clients]))
  monkeypatch.setattr(joining, 'JetlinkModelState', build)
  monkeypatch.setattr(joining, 'REJOIN_DELAY_QUICK', 0.)
  state = joining.join(parts, 1928, 1208, small)
  try:
    assert ready.wait(2)
    ready.clear()
    for _ in range(joining.SMALL_WARMUP_FRAMES):
      assert state.run({}, {}, {}) == 'small'
    assert state.run({}, {}, {}) == 'big'
    assert state.chestnut
    clients[0].dead = True
    assert state.run({}, {}, {}) == 'small'
    assert not state.chestnut
    reset.assert_called_once()
    assert ready.wait(2)
    clients[0].close.assert_called_once()
    assert state.run({}, {}, {}) == 'rejoined'
    assert state.chestnut
    assert link.open_link.call_count == 2
  finally:
    state.close()


def test_engaged_swap_in_does_not_add_no_entry_event():
  from pathlib import Path

  helpers_path = Path(__file__).resolve().parents[4] / 'openpilot/selfdrive/selfdrived/helpers.py'
  source = helpers_path.read_text()
  assert 'if swap.no_entry and not in_control:' in source


def test_owner_bounce_resets_udc_when_high_speed_or_stalled_sink(monkeypatch):
  from jetlink.comma import owner as owner_mod, port

  owner = owner_mod.Owner([], settings=Mock(), chestnut_ids=frozenset())
  owner.built_ios = False
  events = []
  monkeypatch.setattr(owner_mod.time, 'sleep', lambda _s: None)
  monkeypatch.setattr(port, 'run_udc', lambda cmd: events.append(cmd) or True)
  monkeypatch.setattr(gadget, 'read', lambda _p: 'peripheral')

  transport = Mock(bound_udc='a600000.dwc3', lendable=True)
  transport.unbind.side_effect = lambda: events.append('unbind')
  transport.bind.side_effect = lambda udc: events.append(('bind', udc))
  transport.rebind.side_effect = lambda: events.append('rebind') or True
  owner.transport = transport

  # Case A: live sink host downgraded to high-speed triggers unbind -> udc stop/start -> bind.
  monkeypatch.setattr(port, 'power_role', lambda: 'sink')
  monkeypatch.setattr(gadget, 'udc_state', lambda: 'configured')
  monkeypatch.setattr(gadget, 'usb_speed', lambda: 'high-speed')
  assert owner.bounce_gadget() is True
  assert events == ['unbind', 'stop', 'start', ('bind', 'a600000.dwc3')]

  # Case B: live sink host stuck not attached triggers unbind -> udc stop/start -> bind.
  events.clear()
  monkeypatch.setattr(gadget, 'udc_state', lambda: 'not attached')
  monkeypatch.setattr(gadget, 'usb_speed', lambda: None)
  assert owner.bounce_gadget() is True
  assert events == ['unbind', 'stop', 'start', ('bind', 'a600000.dwc3')]

  # Case C: live sink host at super-speed uses plain rebind.
  events.clear()
  monkeypatch.setattr(gadget, 'udc_state', lambda: 'configured')
  monkeypatch.setattr(gadget, 'usb_speed', lambda: 'super-speed')
  assert owner.bounce_gadget() is True
  assert events == ['rebind']

  # Case D: no sink host uses plain rebind.
  events.clear()
  monkeypatch.setattr(port, 'power_role', lambda: 'none')
  monkeypatch.setattr(gadget, 'udc_state', lambda: 'not attached')
  assert owner.bounce_gadget() is True
  assert events == ['rebind']


def test_owner_reopens_gadget_after_port_hold_clears_host_mode(monkeypatch):
  from jetlink.comma import owner as owner_mod

  owner = owner_mod.Owner([], settings=SimpleNamespace(charge_phone=lambda: False, offroad=lambda: True),
                          chestnut_ids=frozenset())
  owner.built_ios = False
  owner.transport = Mock()
  owner.lender = SimpleNamespace(lent=False)

  def hold_update(configured=False, charge=False):
    owner.port.held = True

  monkeypatch.setattr(owner, 'ensure_lender', Mock())
  monkeypatch.setattr(owner.port, 'update', hold_update)
  monkeypatch.setattr(owner, 'switch_mode', lambda offroad, ios: True)
  monkeypatch.setattr(owner, 'close_link', Mock())

  owner.link_step(ios=False, offroad=True)
  owner.link_step(ios=False, offroad=True)
  owner.close_link.assert_called_once()


def test_joining_lag_on_high_speed_closes_and_bounces_for_superspeed(monkeypatch):
  from jetlink.openpilot import joining

  small = SimpleNamespace(chestnut=False, lat_delay=0.1, PLANPLUS_CONTROL=1.0,
                          run=lambda bufs, tfms, inputs, after=None: {'src': 'small'})
  state = joining.JoiningModelState(
    small,
    connect=lambda stop=None: None,
    build=lambda client, spec: None,
    progress=Mock(),
    log=Mock(),
    in_control=lambda: False,
  )
  try:
    monkeypatch.setattr(gadget, 'link_kind', lambda mode=None: 'usb')

    monkeypatch.setattr(gadget, 'usb_speed', lambda: 'high-speed')
    retired_hs = Mock(client=Mock(dead=False, leave=Mock(), t=SimpleNamespace(_bounce=Mock())), trips=None)
    state._close_retired(retired_hs, joining.BEHIND)
    retired_hs.close.assert_called_once()
    retired_hs.client.t._bounce.assert_called_once()

    monkeypatch.setattr(gadget, 'usb_speed', lambda: 'super-speed')
    retired_ss = Mock(client=Mock(dead=False, leave=Mock(), t=SimpleNamespace(_bounce=Mock())), trips=None)
    state._close_retired(retired_ss, joining.BEHIND)
    retired_ss.close.assert_not_called()
    retired_ss.client.t._bounce.assert_not_called()
  finally:
    state.close()
