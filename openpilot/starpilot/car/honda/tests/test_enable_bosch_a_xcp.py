"""Tests for openpilot.starpilot.car.honda.enable_bosch_a_xcp."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

import openpilot.starpilot.car.honda.enable_bosch_a_xcp as tool


def _make_fake_flash_window(*, array_b_base: int, total_size: int, anchor_off: int) -> bytearray:
  """Synthesize a 4 KB or 8 KB flash buffer with realistic VLE Array B constructor instructions."""
  n_pages = ((anchor_off + 0x100) // tool.PAGE_SIZE) + 1
  buf = bytearray(b"\xff" * (n_pages * tool.PAGE_SIZE))

  def _encode_lis_add(addr: int, reg: int) -> bytes:
    hi = (addr >> 16) & 0xFFFF
    lo = addr & 0xFFFF
    if lo >= 0x8000:
      hi = (hi + 1) & 0xFFFF
      simm = lo - 0x10000
    else:
      simm = lo
    w0 = 0x7000E000 | (reg << 21) | (((hi >> 11) & 0x1F) << 16) | (hi & 0x7FF)
    w1 = (7 << 26) | (reg << 21) | (reg << 16) | (simm & 0xFFFF)
    return w0.to_bytes(4, "big") + w1.to_bytes(4, "big")

  buf[anchor_off - 0x320 : anchor_off - 0x318] = _encode_lis_add(array_b_base, 12)
  buf[anchor_off - 0x180 : anchor_off - 0x178] = _encode_lis_add(array_b_base, 11)
  buf[anchor_off - 0x090 : anchor_off - 0x088] = _encode_lis_add(array_b_base, 0)
  buf[anchor_off - 0x20 : anchor_off - 0x1C] = bytes.fromhex("189fa828")
  buf[anchor_off : anchor_off + 4] = bytes.fromhex("70820550" if total_size == 5456 else "70820558")
  buf[anchor_off + 8 : anchor_off + 12] = bytes.fromhex("70800180")
  return buf


class _FakeRadar:
  """Simulates Honda Bosch-A UDS ISO-TP (with FC BS/WAIT + 0x78 ResponsePending) and XCP."""

  def __init__(
    self,
    *,
    fw: str,
    fd07: bytes,
    flash_pages: dict[int, bytes] | None = None,
    banner: bytes | None = None,
    fc_bs: int = 3,
    fc_waits: int = 1,
    pending_count: int = 2,
    tuple_len: int = 4,
    passive_frames: list[tuple] | None = None,
    ignition_line: bool = True,
    fail_write_midway: bool = False,
  ) -> None:
    self.fw = fw
    self.fd07 = bytearray(fd07)
    self.enable_idx = tool.fd07_enable_index(fd07) if len(fd07) in (47, 48) else 7
    self.banner = (banner or (b"\xd5\x7f\xfe{SYSB_TEST_" + fw.encode("ascii"))).ljust(tool.BANNER_LEN, b"\x00")
    self.flash_pages = dict(flash_pages or {})
    self.fc_bs = fc_bs
    self.fc_waits = fc_waits
    self.pending_count = pending_count
    self.tuple_len = tuple_len
    # default: one parked ENGINE_DATA frame on the powertrain bus, as a real car sends
    self.passive_frames = list(passive_frames if passive_frames is not None else [(0x158, 0, bytes(8), 0)])
    self._passive_drained = False
    self.ignition_line = ignition_line
    self.fail_write_midway = fail_write_midway

    self.bootstub = False
    self.safety_mode = tool.SAFETY_SILENT
    self.safety_history: list[int] = []
    self.heartbeats = 0
    self.closed = False

    self.session = 0x01
    self.uds_unlocked = False
    self.uds_seed = bytes.fromhex("985fc798")
    self.xcp_connected = False
    self.xcp_unlocked = False
    self.xcp_seed = b"\x12\x34\x56\x78"
    self.nvm_writes = 0
    self.sent_frames: list[tuple[int, bytes, int]] = []

    self._rx_queue: list[tuple] = []
    self._tx_buf = bytearray()
    self._tx_expected = 0
    self._tx_seq = 1
    self._tx_in_block = 0
    self._out_chunks: list[bytes] = []

  def _read_flash(self, addr: int, sz: int) -> bytes:
    if tool.FLASH_APP_LO <= addr and addr + sz <= tool.FLASH_APP_LO + tool.BANNER_LEN:
      off = addr - tool.FLASH_APP_LO
      return self.banner[off : off + sz]
    page = (addr // tool.PAGE_SIZE) * tool.PAGE_SIZE
    off = addr - page
    raw = self.flash_pages.get(page, b"\xff" * tool.PAGE_SIZE)
    return raw[off : off + sz]

  def _enqueue(self, addr: int, data: bytes, bus: int = tool.DEFAULT_BUS) -> None:
    if self.tuple_len == 4:
      self._rx_queue.append((addr, 0, bytes(data), bus))
    else:
      self._rx_queue.append((addr, bytes(data), bus))

  def _send_uds_payload(self, payload: bytes) -> None:
    if len(payload) <= 7:
      self._enqueue(tool.UDS_RX, bytes([len(payload)]) + payload + bytes(7 - len(payload)))
      return
    total = len(payload)
    ff = bytes([0x10 | ((total >> 8) & 0x0F), total & 0xFF]) + payload[:6]
    self._enqueue(tool.UDS_RX, ff)
    self._out_chunks = []
    pos = 6
    seq = 1
    while pos < total:
      chunk = payload[pos : pos + 7]
      self._out_chunks.append((bytes([0x20 | (seq & 0x0F)]) + chunk).ljust(8, b"\x00"))
      pos += len(chunk)
      seq = (seq + 1) & 0x0F

  def set_safety_mode(self, mode: int) -> None:
    self.safety_mode = int(mode)
    self.safety_history.append(self.safety_mode)

  def health(self) -> dict:
    return {"ignition_line": self.ignition_line, "ignition_can": False}

  def send_heartbeat(self, engaged: bool = False) -> None:
    self.heartbeats += 1

  def close(self) -> None:
    self.closed = True

  def can_recv(self) -> list[tuple]:
    if self.safety_mode == tool.SAFETY_SILENT and self.passive_frames:
      if not self._passive_drained:
        self._passive_drained = True
        return []
      return list(self.passive_frames)  # a parked car keeps sending its speed frames
    out = list(self._rx_queue)
    self._rx_queue.clear()
    return out

  def can_send(self, addr: int, data: bytes, bus: int) -> None:
    pkt = bytes(data)
    self.sent_frames.append((addr, pkt, bus))
    if self.safety_mode != tool.SAFETY_ALLOUTPUT or bus != tool.DEFAULT_BUS:
      return
    if addr == tool.UDS_TX:
      self._handle_uds_frame(pkt)
    elif addr == tool.XCP_TX:
      self._handle_xcp_frame(pkt)

  def _handle_uds_frame(self, pkt: bytes) -> None:
    pci = pkt[0] & 0xF0
    if pci == 0x00:
      n = pkt[0] & 0x0F
      self._process_uds_request(pkt[1 : 1 + n])
    elif pci == 0x10:
      self._tx_expected = ((pkt[0] & 0x0F) << 8) | pkt[1]
      self._tx_buf = bytearray(pkt[2:])
      self._tx_seq = 1
      self._tx_in_block = 0
      for _ in range(self.fc_waits):
        self._enqueue(tool.UDS_RX, b"\x31\x00\x00" + bytes(5))
      self._enqueue(tool.UDS_RX, bytes([0x30, self.fc_bs, 0x00]) + bytes(5))
    elif pci == 0x20:
      assert (pkt[0] & 0x0F) == (self._tx_seq & 0x0F)
      self._tx_seq = (self._tx_seq + 1) & 0x0F
      self._tx_buf.extend(pkt[1:])
      self._tx_in_block += 1
      if len(self._tx_buf) >= self._tx_expected:
        self._process_uds_request(bytes(self._tx_buf[: self._tx_expected]))
      elif self.fc_bs > 0 and self._tx_in_block >= self.fc_bs:
        self._tx_in_block = 0
        self._enqueue(tool.UDS_RX, bytes([0x30, self.fc_bs, 0x00]) + bytes(5))
    elif pci == 0x30 and (pkt[0] & 0x0F) == 0:
      for cf in self._out_chunks:
        self._enqueue(tool.UDS_RX, cf)
      self._out_chunks = []

  def _process_uds_request(self, req: bytes) -> None:
    if req == b"\x22\xf1\x81":
      self._send_uds_payload(b"\x62\xf1\x81" + self.fw.encode("ascii"))
    elif req == b"\x10\x60":
      self.session = 0x60
      self._send_uds_payload(b"\x50\x60")
    elif req == b"\x10\x01":
      self.session = 0x01
      self.uds_unlocked = False
      self._send_uds_payload(b"\x50\x01")
    elif req == b"\x27\x61":
      assert self.session == 0x60
      self._send_uds_payload(b"\x67\x61" + self.uds_seed)
    elif req[:2] == b"\x27\x62":
      assert self.session == 0x60
      if req[2:] != tool.key31(self.uds_seed):
        self._send_uds_payload(b"\x7f\x27\x35")
      else:
        self.uds_unlocked = True
        self._send_uds_payload(b"\x67\x62")
    elif req == b"\x22\xfd\x07":
      if self.session != 0x60 or not self.uds_unlocked:
        self._send_uds_payload(b"\x7f\x22\x33")
      else:
        self._send_uds_payload(b"\x62\xfd\x07" + bytes(self.fd07))
    elif req[:3] == b"\x2e\xfd\x07":
      if self.session != 0x60 or not self.uds_unlocked:
        self._send_uds_payload(b"\x7f\x2e\x33")
        return
      if self.fail_write_midway:
        self._send_uds_payload(b"\x7f\x2e\x72")
        return
      for _ in range(self.pending_count):
        self._send_uds_payload(b"\x7f\x2e\x78")
      self.fd07 = bytearray(req[3:])
      self.nvm_writes += 1
      self._send_uds_payload(b"\x6e\xfd\x07")
    else:
      self._send_uds_payload(bytes([0x7F, req[0], 0x11]))

  def _handle_xcp_frame(self, pkt: bytes) -> None:
    if self.fd07[self.enable_idx] != 1:
      return
    cmd = pkt[0]
    if cmd == 0xFF:
      self.xcp_connected = True
      self._enqueue(tool.XCP_RX, b"\xff\x05\x01\x08\x00\x08\x01\x01")
    elif cmd == 0xFE:
      self.xcp_connected = False
      self.xcp_unlocked = False
      self._enqueue(tool.XCP_RX, b"\xff" + bytes(7))
    elif cmd == 0xFD:
      prot = 0x00 if self.xcp_unlocked else 0x04
      self._enqueue(tool.XCP_RX, bytes([0xFF, 0x00, prot, 0, 0, 0]))
    elif cmd == 0xF8:
      self._enqueue(tool.XCP_RX, b"\xff\x04" + self.xcp_seed + bytes(2))
    elif cmd == 0xF7:
      assert pkt[2:6] == tool.key_for_seed(self.xcp_seed)
      self.xcp_unlocked = True
      self._enqueue(tool.XCP_RX, b"\xff" + bytes(7))
    elif cmd == 0xF4:
      assert self.xcp_unlocked
      sz = pkt[1]
      addr = int.from_bytes(pkt[4:8], "big")
      self._enqueue(tool.XCP_RX, (b"\xff" + self._read_flash(addr, sz)).ljust(8, b"\x00"))
    else:
      raise AssertionError(f"Unexpected XCP cmd 0x{cmd:02x}")


def _run(radar: _FakeRadar, argv: list[str]) -> dict:
  return tool.run(argv, panda=radar, skip_proc_check=True, passive_listen_s=0.01, post_write_wait_s=0.01)


def test_keys_and_fd07_enable_index_golden():
  seed = bytes.fromhex("985fc798")
  xored = (int.from_bytes(seed, "big") ^ 0xB21ACD23).to_bytes(4, "big")
  assert tool.key31(seed) == bytes([xored[1], xored[3], xored[0], xored[2]])
  assert len(tool.key_for_seed(bytes.fromhex("12345678"))) == 4
  assert tool.fd07_enable_index(bytes(48)) == 7
  assert tool.fd07_enable_index(bytes(47)) == 6
  with pytest.raises(ValueError):
    tool.fd07_enable_index(bytes(46))


def test_enable_backup_idempotency_disable_and_restore(tmp_path):
  fd07_init = bytes.fromhex("010d271821" + "00" * 43)
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07_init, tuple_len=4)
  bdir = tmp_path / "backups"

  st = _run(radar, ["--status", "--backup-dir", str(bdir)])
  assert st["xcp_pre_connect"] is None
  assert st["fd07_before_val"] == 0
  assert st["wrote_fd07"] is False
  assert radar.nvm_writes == 0
  assert radar.session == 0x01 and radar.safety_mode == tool.SAFETY_SILENT

  en = _run(radar, ["--enable", "--parked", "--backup-dir", str(bdir)])
  assert en["wrote_fd07"] is True
  assert radar.nvm_writes == 1
  assert radar.fd07[7] == 1
  assert "SYSB_TEST_36802-TBA-A150" in en["banner_ascii"]
  factory_path = Path(en["factory_backup_path"])
  ts_backup = Path(en["backup_path"])
  assert factory_path.is_file() and ts_backup.is_file()
  assert bytes.fromhex(json.loads(factory_path.read_text())["original_hex"]) == fd07_init

  en2 = _run(radar, ["--enable", "--parked", "--backup-dir", str(bdir)])
  assert en2["wrote_fd07"] is False
  assert radar.nvm_writes == 1
  assert bytes.fromhex(json.loads(factory_path.read_text())["original_hex"]) == fd07_init

  dis = _run(radar, ["--disable", "--parked", "--backup-dir", str(bdir)])
  assert dis["wrote_fd07"] is True
  assert radar.nvm_writes == 2
  assert radar.fd07[7] == 0
  assert dis["xcp_post_connect"] is None

  _run(radar, ["--enable", "--parked", "--backup-dir", str(bdir)])
  assert radar.fd07[7] == 1
  res = _run(radar, ["--restore", str(factory_path), "--parked", "--backup-dir", str(bdir)])
  assert res["wrote_fd07"] is True
  assert bytes(radar.fd07) == fd07_init
  assert res["xcp_post_connect"] is None


def test_tla_47byte_fd07_uses_index_6(tmp_path):
  radar = _FakeRadar(fw="36802-TLA-A070", fd07=bytes(47), tuple_len=3)
  res = _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path / "bk")])
  assert res["enable_byte_idx"] == 6
  assert radar.fd07[6] == 1 and radar.fd07[7] == 0


def test_safety_gates_and_failure_cleanup(tmp_path):
  fd07 = bytes(48)
  moving_frame = (0x158, 0, (1234).to_bytes(2, "big") + bytes(6), tool.DEFAULT_BUS)
  radar_moving = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, passive_frames=[moving_frame])
  with pytest.raises(RuntimeError, match="Vehicle moving"):
    _run(radar_moving, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert tool.SAFETY_ALLOUTPUT not in radar_moving.safety_history

  radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07)
  with pytest.raises(RuntimeError, match="--parked"):
    _run(radar, ["--enable"])

  radar_bad_fw = _FakeRadar(fw="00000-XXX-0000", fd07=fd07)
  with pytest.raises(RuntimeError, match="36802-"):
    _run(radar_bad_fw, ["--status"])
  assert radar_bad_fw.session == 0x01 and radar_bad_fw.safety_mode == tool.SAFETY_SILENT

  bad_fd07 = bytearray(48)
  bad_fd07[7] = 0xFF
  radar_bad_val = _FakeRadar(fw="36802-TBA-A150", fd07=bytes(bad_fd07))
  with pytest.raises(RuntimeError, match="0xff"):
    _run(radar_bad_val, ["--enable", "--parked", "--backup-dir", str(tmp_path)])

  radar_fail = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, fail_write_midway=True)
  with pytest.raises(RuntimeError, match="7f2e72"):
    _run(radar_fail, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert radar_fail.session == 0x01 and radar_fail.safety_mode == tool.SAFETY_SILENT


def test_enable_and_survey_synthetic_vle_variants(tmp_path):
  # 1. 16-byte header (5464 B, kin=+16, lat=+22, 48B FD07) in 0xA8000
  blob_16 = bytes(_make_fake_flash_window(array_b_base=0x400371A4, total_size=5464, anchor_off=0x0900))
  radar_16 = _FakeRadar(
    fw="36802-TBA-A160",
    fd07=bytes(48),
    flash_pages={0xA8000: blob_16[: tool.PAGE_SIZE]},
  )
  out_16 = tmp_path / "tba_survey.json"
  res_16 = _run(
    radar_16,
    ["--enable", "--parked", "--survey", "--backup-dir", str(tmp_path / "bk16"), "--survey-out", str(out_16)],
  )
  assert res_16["wrote_fd07"] is True
  rec_16 = json.loads(out_16.read_text())["reconstructed"]
  assert rec_16["array_b_base"] == "0x400371a4"
  assert rec_16["hdr"] == 16 and rec_16["rec0"] == "0x400371b4"
  assert rec_16["kin_offset"] == 16 and rec_16["lat_offset"] == 22

  # 2. 8-byte header (5456 B, kin=+18, lat=+24, 47B FD07) with cross-page backtrack 0xA8180 -> 0xA7000
  blob_8 = bytes(_make_fake_flash_window(array_b_base=0x40034CA8, total_size=5456, anchor_off=0x1180))
  radar_8 = _FakeRadar(
    fw="36802-TLA-A070",
    fd07=bytes(47),
    flash_pages={0xA7000: blob_8[: tool.PAGE_SIZE], 0xA8000: blob_8[tool.PAGE_SIZE : 2 * tool.PAGE_SIZE]},
  )
  out_8 = tmp_path / "tla_survey.json"
  res_8 = _run(
    radar_8,
    ["--enable", "--parked", "--survey", "--backup-dir", str(tmp_path / "bk8"), "--survey-out", str(out_8)],
  )
  assert res_8["enable_byte_idx"] == 6
  saved_8 = json.loads(out_8.read_text())
  rec_8 = saved_8["reconstructed"]
  assert rec_8["array_b_base"] == "0x40034ca8"
  assert rec_8["hdr"] == 8 and rec_8["rec0"] == "0x40034cb0"
  assert rec_8["kin_offset"] == 18 and rec_8["lat_offset"] == 24
  assert len(saved_8["pages"]) == 2
  for p in saved_8["pages"]:
    assert len(p["sha256"]) == 64 and hashlib.sha256(b"").name == "sha256"

  # 3. --survey-only on an already-enabled radar makes 0 NVM writes and validates every CTO
  out_only = tmp_path / "survey_only.json"
  pre_writes = radar_8.nvm_writes
  pre_hb = radar_8.heartbeats
  res_only = _run(radar_8, ["--survey-only", "--survey-out", str(out_only)])
  assert radar_8.nvm_writes == pre_writes
  assert radar_8.heartbeats > pre_hb
  assert res_only["survey"]["reconstructed"]["array_b_base"] == "0x40034ca8"
  for addr, pkt, _bus in radar_8.sent_frames:
    if addr == tool.XCP_TX:
      tool.validate_xcp_cto(pkt)


def test_parked_check_fails_closed_without_speed_frames(tmp_path):
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=bytes(48), passive_frames=[])
  with pytest.raises(RuntimeError, match="0x158"):
    _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert tool.SAFETY_ALLOUTPUT not in radar.safety_history


def test_parked_check_reads_speed_from_powertrain_bus(tmp_path):
  moving_pt = (0x158, 0, (1234).to_bytes(2, "big") + bytes(6), 0)
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=bytes(48), passive_frames=[moving_pt])
  with pytest.raises(RuntimeError, match="Vehicle moving"):
    _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert tool.SAFETY_ALLOUTPUT not in radar.safety_history
