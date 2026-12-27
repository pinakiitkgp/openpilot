"""Tests for the local xcpd -> pandad XCP tx channel. Stdlib + pytest only (no cereal)."""
from __future__ import annotations

import shutil
import socket
import struct
import tempfile
import time
from pathlib import Path

import pytest

from openpilot.starpilot.car.honda import xcp_tx_channel as ch
from openpilot.starpilot.car.honda.xcp_tx_channel import XcpTxReceiver, XcpTxSender

CTO, BUS = ch.XCP_CTO, ch.XCP_BUS
STATUS = b"\xfd" + bytes(7)
CONNECT = b"\xff" + bytes(7)


@pytest.fixture
def sock_path():
  d = tempfile.mkdtemp(dir="/tmp", prefix="xtx")
  try:
    yield Path(d) / "t.sock"
  finally:
    shutil.rmtree(d, ignore_errors=True)


def _raw(sock_path, magic=b"XTX1", mono_ns=None, addr=CTO, bus=BUS, dlen=8, data=STATUS):
  mono_ns = time.monotonic_ns() if mono_ns is None else mono_ns
  s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  s.sendto(struct.pack("<4sQIBB8s", magic, mono_ns, addr, bus, dlen, data), str(sock_path))
  s.close()


def test_constants_match_logger():
  logger = pytest.importorskip("openpilot.starpilot.car.honda.xcp_radar_logger")
  assert (ch.XCP_CTO, ch.XCP_BUS) == (logger.XCP_CTO, logger.XCP_BUS)


def test_default_path():
  assert ch.default_xcp_tx_path().name == "honda_xcp_tx.sock"


def test_roundtrip_in_order(sock_path):
  rx = XcpTxReceiver(sock_path)
  tx = XcpTxSender(sock_path)
  assert sock_path.stat().st_mode & 0o777 == 0o600
  assert tx.send(CTO, CONNECT, BUS)
  assert tx.send(CTO, STATUS, BUS)
  assert rx.drain() == [(CTO, CONNECT, BUS), (CTO, STATUS, BUS)]
  assert rx.drain() == []
  assert rx.dropped == 0
  tx.close()
  rx.close()
  assert not sock_path.exists()


def test_oversize_data_returns_false(sock_path):
  rx = XcpTxReceiver(sock_path)
  tx = XcpTxSender(sock_path)
  assert tx.send(CTO, bytes(9), BUS) is False
  assert rx.drain() == []
  rx.close()


def test_allowlist_drop(sock_path):
  rx = XcpTxReceiver(sock_path)
  _raw(sock_path, addr=0x123)
  _raw(sock_path, bus=0)
  _raw(sock_path, data=b"\xaa" * 8)
  _raw(sock_path, dlen=3)
  _raw(sock_path)
  assert rx.drain() == [(CTO, STATUS, BUS)]
  assert rx.dropped == 4
  rx.close()


def test_stale_and_future_drop(sock_path):
  rx = XcpTxReceiver(sock_path)
  now = 10_000_000_000
  _raw(sock_path, mono_ns=now - 1_000_000_001)
  _raw(sock_path, mono_ns=now + 100_000_001)
  _raw(sock_path, mono_ns=now - 1_000_000_000)
  _raw(sock_path, mono_ns=now + 100_000_000)
  assert rx.drain(now_ns=now) == [(CTO, STATUS, BUS), (CTO, STATUS, BUS)]
  assert rx.dropped == 2
  rx.close()


def test_bad_magic_size_dlen_drop(sock_path):
  rx = XcpTxReceiver(sock_path)
  _raw(sock_path, magic=b"NOPE")
  _raw(sock_path, dlen=9)
  s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  s.sendto(b"short", str(sock_path))
  s.sendto(b"\0" * 40, str(sock_path))
  s.close()
  _raw(sock_path)
  assert rx.drain() == [(CTO, STATUS, BUS)]
  assert rx.dropped == 4
  rx.close()


def test_max_frames_cap(sock_path):
  rx = XcpTxReceiver(sock_path)
  tx = XcpTxSender(sock_path)
  for i in range(5):
    assert tx.send(CTO, bytes([0xF4, 1, 0, 0, 0, 3, 0, i]), BUS)
  assert [d[-1] for _, d, _ in rx.drain(max_frames=2)] == [0, 1]
  assert [d[-1] for _, d, _ in rx.drain(max_frames=2)] == [2, 3]
  assert [d[-1] for _, d, _ in rx.drain()] == [4]
  rx.close()


def test_sender_false_without_receiver(sock_path):
  tx = XcpTxSender(sock_path)
  assert tx.send(CTO, STATUS, BUS) is False  # ENOENT
  rx = XcpTxReceiver(sock_path)
  rx.close()
  assert tx.send(CTO, STATUS, BUS) is False  # socket file gone
  tx.close()
  assert tx.send(CTO, STATUS, BUS) is False  # nothing listening, still no raise


def test_receiver_never_raises_after_close(sock_path):
  rx = XcpTxReceiver(sock_path)
  rx.close()
  assert rx.drain() == []
  rx.close()


def test_receiver_replaces_stale_socket_file(sock_path):
  rx1 = XcpTxReceiver(sock_path)
  assert rx1._sock is not None
  rx1._sock.close()  # leave a stale socket file behind, as after a crash
  assert sock_path.exists()
  rx2 = XcpTxReceiver(sock_path)
  assert XcpTxSender(sock_path).send(CTO, STATUS, BUS)
  assert rx2.drain() == [(CTO, STATUS, BUS)]
  rx2.close()


# Shared with openpilot/selfdrive/pandad/tests/test_xcp_tx_parse.cc, which decodes the same bytes in C++.
GOLDEN_HEX = "5854583108070605040302017900c01e0108fd00000000000000"


def test_wire_format_matches_pandad_golden_vector(monkeypatch, sock_path):
  monkeypatch.setattr(ch.time, "monotonic_ns", lambda: 0x0102030405060708)
  rx = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
  rx.bind(str(sock_path))
  try:
    assert XcpTxSender(sock_path).send(CTO, STATUS, BUS) is True
    assert rx.recv(64).hex() == GOLDEN_HEX
  finally:
    rx.close()


@pytest.mark.parametrize("pkt", [b"", b"\xff", bytes(8), b"\xf4\x08" + bytes(6), b"\xf4\x01\x00\x01" + bytes(4),
                                 b"\xf8" + bytes(7), b"\xf7\x04" + bytes(5) + b"\x01", b"\xfe\x01" + bytes(6)])
def test_invalid_commands_rejected_at_both_ends(sock_path, pkt):
  rx = XcpTxReceiver(sock_path)
  assert not XcpTxSender(sock_path).send(CTO, pkt, BUS)
  _raw(sock_path, data=pkt, dlen=len(pkt))
  assert not rx.drain() and rx.dropped == 1
  rx.close()


@pytest.mark.parametrize("addr,allowed", [(0x2FFFF, False), (0x30000, True), (0x17FFF9, True), (0x17FFFA, False),
                                          (0x4002FFFF, False), (0x40030000, True), (0x400360FC, True), (0x4003BFF9, True),
                                          (0x4003BFFA, False), (0xFFFFFFFF, False)])
def test_only_survey_and_array_b_windows(addr, allowed):
  assert ch._valid_request(bytes([0xF4, 7, 0, 0]) + addr.to_bytes(4, "big")) == allowed
