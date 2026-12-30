"""Tests for openpilot.starpilot.car.honda.enable_bosch_a_xcp."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

from opendbc.car.honda.hondacan import honda_checksum
from openpilot.starpilot.car.honda import xcp_auto_setup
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
    drop_upload_from: int | None = None,
    drop_range: tuple[int, int] | None = None,
    heartbeat_timeout_frames: int | None = None,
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
    # default: a stopped car streaming valid 0 km/h ENGINE_DATA frames on every run; a given list is delivered once (so [] = silent bus)
    self.gear_frames = [_gear_frame(i) for i in range(4)]
    self.active_frames = _speed_frames(0, 4)
    self._passive_stream = passive_frames is None
    self.passive_frames = [_speed_frame(0, counter=i) for i in range(4)] if passive_frames is None else list(passive_frames)
    self._passive_drained = False
    self.ignition_line = ignition_line
    self.fail_write_midway = fail_write_midway
    self.drop_upload_from = drop_upload_from  # SHORT_UPLOADs at/after this addr get no reply (simulated silent region)

    self.drop_range = drop_range  # SHORT_UPLOADs overlapping [lo, hi) get no reply; pages above hi stay readable

    self.bootstub = False
    self.safety_mode = tool.SAFETY_SILENT
    self.safety_history: list[int] = []
    self.heartbeats = 0
    # Panda firmware goes SAFETY_SILENT when the host stops heartbeating. Modeled by frame
    # count (deterministic) instead of the real 5 s wall clock.
    self.heartbeat_timeout_frames = heartbeat_timeout_frames
    self._frames_since_hb = 0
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
    return {"ignition_line": self.ignition_line, "ignition_can": False, "controls_allowed": False, "safety_mode": self.safety_mode}

  def send_heartbeat(self, engaged: bool = False) -> None:
    self.heartbeats += 1
    self._frames_since_hb = 0

  def close(self) -> None:
    self.closed = True

  def can_recv(self) -> list[tuple]:
    if self.safety_mode == tool.SAFETY_SILENT:
      if not self._passive_drained:
        self._passive_drained = True
        return []
      out = list(self.passive_frames)
      if not self._passive_stream:
        self.passive_frames.clear()
      return out + self.gear_frames
    out = list(self._rx_queue)
    self._rx_queue.clear()
    return out + self.active_frames + self.gear_frames

  def can_send(self, addr: int, data: bytes, bus: int) -> None:
    pkt = bytes(data)
    self.sent_frames.append((addr, pkt, bus))
    if self.heartbeat_timeout_frames is not None:
      self._frames_since_hb += 1
      if self._frames_since_hb > self.heartbeat_timeout_frames:
        self.safety_mode = tool.SAFETY_SILENT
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
      if self.drop_upload_from is not None and addr + sz > self.drop_upload_from:
        return  # silent: no XCP_RX reply, so the client times out on this chunk
      if self.drop_range is not None and addr < self.drop_range[1] and addr + sz > self.drop_range[0]:
        return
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


def _gear_frame(counter, gear=1, addr=0x191, valid=True):
  data = bytearray(8)
  data[5 if addr == 0x191 else 4] = gear
  if addr == 0x191:
    data[0] = 1
    if valid:
      data[5] |= 0x20
  data[7] = counter << 4
  data[7] |= honda_checksum(addr, None, data)
  return (addr, bytes(data), tool.DEFAULT_BUS)


def _speed_frame(raw: int, bus: int | None = None, counter: int = 0, *, checksum: bool = True, length: int = 8) -> tuple:
  # ENGINE_DATA 0x158 (DBC: 8 bytes, COUNTER 61|2, CHECKSUM 59|4 in byte 7)
  dat = bytearray(raw.to_bytes(2, "big") + bytes(6))
  dat[7] = (counter & 3) << 4
  if checksum:
    dat[7] |= honda_checksum(0x158, None, dat)
  return (0x158, 0, bytes(dat[:length]), tool.DEFAULT_BUS if bus is None else bus)


def _speed_frames(raw: int, n: int, bus: int | None = None) -> list[tuple]:
  return [_speed_frame(raw, bus, counter=i) for i in range(n)]


def test_parked_check_ignores_malformed_speed_frames(tmp_path):
  fd07 = bytes(48)
  n = tool.MIN_STANDSTILL_SPEED_SAMPLES
  bad_counter = [_speed_frame(0, counter=0)] * n  # counter never advances
  for frames in ([_speed_frame(0, counter=i, length=2) for i in range(n)],
                 [_speed_frame(0, counter=i, checksum=False) for i in range(n)],
                 bad_counter):
    radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, passive_frames=frames)
    with pytest.raises(RuntimeError, match="Could not read vehicle speed"):
      _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
    assert tool.SAFETY_ALLOUTPUT not in radar.safety_history and radar.nvm_writes == 0
  # malformed frames are neither counted nor treated as moving; a corrupt high speed does not trip the moving check
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, passive_frames=[_speed_frame(5000, checksum=False, counter=1), *_speed_frames(0, n)])
  assert _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])["standstill_check"]["speed_samples"] == n
  # a valid moving frame refuses
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, passive_frames=_speed_frames(1234, n))
  with pytest.raises(RuntimeError, match="Vehicle moving"):
    _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  # a well-formed moving frame refuses even when its counter skips (Codex: 3 stopped frames then 1 km/h, counter jump)
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, passive_frames=[*_speed_frames(0, n), _speed_frame(100, counter=n + 1)])
  with pytest.raises(RuntimeError, match="Vehicle moving"):
    _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert tool.SAFETY_ALLOUTPUT not in radar.safety_history and radar.nvm_writes == 0


def test_parked_check_needs_valid_speed_samples(tmp_path):
  fd07 = bytes(48)
  other_bus = tool.DEFAULT_BUS + 1
  # no samples at all, only the 0xFFFF "invalid" sentinel, speed on another bus, or too few samples: all refuse before any write
  for frames in ([], _speed_frames(0xFFFF, 5), _speed_frames(0, 5, other_bus), _speed_frames(0, tool.MIN_STANDSTILL_SPEED_SAMPLES - 1)):
    radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, passive_frames=frames)
    with pytest.raises(RuntimeError, match="Could not read vehicle speed.*ignition is on"):
      _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
    assert tool.SAFETY_ALLOUTPUT not in radar.safety_history and radar.nvm_writes == 0
  # enough valid ~0 samples pass and are reported
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=fd07, passive_frames=_speed_frames(0, tool.MIN_STANDSTILL_SPEED_SAMPLES))
  res = _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert res["standstill_check"]["speed_samples"] == tool.MIN_STANDSTILL_SPEED_SAMPLES


def test_safety_gates_and_failure_cleanup(tmp_path):
  fd07 = bytes(48)
  moving_frame = _speed_frame(1234)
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
  res_only = _run(radar_8, ["--survey-only", "--survey-out", str(out_only)])
  assert radar_8.nvm_writes == pre_writes
  assert res_only["survey"]["reconstructed"]["array_b_base"] == "0x40034ca8"
  for addr, pkt, _bus in radar_8.sent_frames:
    if addr == tool.XCP_TX:
      tool.validate_xcp_cto(pkt)


def test_survey_partial_on_midpage_timeout_is_not_fatal(tmp_path, monkeypatch):
  # A SHORT_UPLOAD that never answers mid-page (observed on the car at ~0xa7b80) must
  # not abort the run: the enable/flash already succeeded, so run() returns normally
  # (=> main() exit 0) and a PARTIAL survey JSON is written with incomplete=True.
  monkeypatch.setattr(tool, "SURVEY_READ_TIMEOUT", 0.02)
  monkeypatch.setattr(tool, "SURVEY_READ_RETRIES", 2)
  monkeypatch.setattr(tool, "SURVEY_READ_PACE", 0.0)

  blob_8 = bytes(_make_fake_flash_window(array_b_base=0x40034CA8, total_size=5456, anchor_off=0x1180))
  radar = _FakeRadar(
    fw="36802-TLA-A070",
    fd07=bytes(47),
    flash_pages={0xA7000: blob_8[: tool.PAGE_SIZE], 0xA8000: blob_8[tool.PAGE_SIZE : 2 * tool.PAGE_SIZE]},
    drop_upload_from=0xA7B80,  # first survey page is 0xA7000; go silent partway through it
  )
  out = tmp_path / "partial_survey.json"
  res = _run(  # must NOT raise
    radar,
    ["--enable", "--parked", "--survey", "--backup-dir", str(tmp_path / "bk"), "--survey-out", str(out)],
  )
  assert res["wrote_fd07"] is True  # enable still completed
  saved = json.loads(out.read_text())
  assert saved["incomplete"] is True
  assert saved["survey_error"]["page_addr"] == "0xa7000"
  assert saved["banner_sha256"]  # banner (below the drop addr) was still read


def test_survey_skips_unreadable_page_and_records_later_pages(tmp_path, monkeypatch):
  # A dead region part-way through the first page must not zero the survey: that page is
  # abandoned, listed in failed_pages, and the later (readable) pages are still recorded.
  monkeypatch.setattr(tool, "SURVEY_READ_TIMEOUT", 0.02)
  monkeypatch.setattr(tool, "SURVEY_READ_RETRIES", 2)
  monkeypatch.setattr(tool, "SURVEY_READ_PACE", 0.0)

  blob_8 = bytes(_make_fake_flash_window(array_b_base=0x40034CA8, total_size=5456, anchor_off=0x1180))
  radar = _FakeRadar(
    fw="36802-TLA-A070",
    fd07=bytes(47),
    flash_pages={0xA7000: blob_8[: tool.PAGE_SIZE], 0xA8000: blob_8[tool.PAGE_SIZE : 2 * tool.PAGE_SIZE]},
    drop_range=(0xA7B80, 0xA7C00),  # dead window inside page 0xA7000 only
  )
  out = tmp_path / "skip_survey.json"
  res = _run(
    radar,
    ["--enable", "--parked", "--survey", "--backup-dir", str(tmp_path / "bk"), "--survey-out", str(out)],
  )
  assert res["wrote_fd07"] is True
  saved = json.loads(out.read_text())
  assert saved["incomplete"] is True
  assert saved["survey_error"]["page_addr"] == "0xa7000"
  assert "0xa7000" in [f["page_addr"] for f in saved["failed_pages"]]
  captured = [p["page_addr"] for p in saved["pages"]]
  assert "0xa7000" not in captured
  assert "0xa8000" in captured


def test_survey_page_overrides_default_unchanged():
  args = tool.parse_args(["--enable", "--parked", "--survey"])
  assert args.survey_pages is None and args.survey_scan is None
  assert tool.survey_pages_from_args(args) == tool.SURVEY_CTOR_PAGES


def test_survey_pages_hex_parse():
  args = tool.parse_args(["--survey-only", "--survey-pages", "0x31000, 0x40000,0x17F000"])
  assert tool.survey_pages_from_args(args) == (0x31000, 0x40000, 0x17F000)


def test_survey_scan_expansion_and_default_step():
  args = tool.parse_args(["--survey-only", "--survey-scan", "0x30000", "0x33000"])
  assert tool.survey_pages_from_args(args) == (0x30000, 0x31000, 0x32000)
  args = tool.parse_args(["--survey-only", "--survey-scan", "0x30000", "0x38000", "0x4000"])
  assert tool.survey_pages_from_args(args) == (0x30000, 0x34000)
  # HI is exclusive and the last page must still fit below FLASH_APP_HI
  assert tool.expand_survey_scan(0x17F000, 0x180000) == (0x17F000,)


@pytest.mark.parametrize(
  "argv",
  [
    ["--survey-only", "--survey-pages", "0x2F000"],  # below FLASH_APP_LO
    ["--survey-only", "--survey-pages", "0x180000"],  # at FLASH_APP_HI (page would overrun)
    ["--survey-only", "--survey-pages", "0x31080"],  # misaligned
    ["--survey-only", "--survey-pages", "zzz"],
    ["--survey-only", "--survey-scan", "0x30000", "0x181000"],  # runs past FLASH_APP_HI
    ["--survey-only", "--survey-scan", "0x30000", "0x32000", "0x800"],  # step not page multiple
    ["--survey-only", "--survey-scan", "0x32000", "0x30000"],  # LO >= HI
    ["--survey-only", "--survey-scan", "0x30000"],  # missing HI
    ["--survey-only", "--survey-pages", "0x31000", "--survey-scan", "0x30000", "0x31000"],  # both
    ["--enable", "--parked", "--survey-pages", "0x31000"],  # needs --survey
  ],
)
def test_survey_override_rejects_bad_input(argv):
  with pytest.raises(SystemExit):
    tool.parse_args(argv)


def test_survey_override_reaches_flash_survey(tmp_path, monkeypatch):
  seen: list[tuple[int, ...]] = []

  def fake_survey(xcp, *, radar_fw, out_path, pages_to_scan=tool.SURVEY_CTOR_PAGES):
    seen.append(tuple(pages_to_scan))
    return {"pages": [], "incomplete": False, "banner_ascii": "", "reconstructed": None}

  monkeypatch.setattr(tool, "run_flash_survey", fake_survey)
  radar = _FakeRadar(fw="36802-THR-A220", fd07=bytes(47), flash_pages={})
  _run(radar, ["--enable", "--parked", "--survey", "--survey-scan", "0x30000", "0x32000", "--backup-dir", str(tmp_path / "bk")])
  assert seen == [(0x30000, 0x31000)]


def _survey_only_after_enable(tmp_path, monkeypatch, radar, *, read_timeout=0.01):
  monkeypatch.setattr(tool, "SURVEY_READ_TIMEOUT", read_timeout)
  monkeypatch.setattr(tool, "SURVEY_READ_RETRIES", 2)
  monkeypatch.setattr(tool, "SURVEY_READ_PACE", 0.0)
  monkeypatch.setattr(tool, "HEARTBEAT_INTERVAL_S", 0.0)  # heartbeat every frame under the fake
  out = tmp_path / "hb_survey.json"
  _run(radar, ["--enable", "--parked", "--survey", "--backup-dir", str(tmp_path / "bk"), "--survey-out", str(out)])
  return json.loads(out.read_text())


def test_survey_keeps_panda_alive_with_heartbeats(tmp_path, monkeypatch):
  # Field failure (THR-A220, TWA-A080): with pandad stopped, the panda went SILENT ~5 s into
  # the survey and every later page timed out. The fake drops to SILENT after 50 frames with
  # no heartbeat; a two-page survey (~1,200 frames) must still complete.
  blob_8 = bytes(_make_fake_flash_window(array_b_base=0x40034CA8, total_size=5456, anchor_off=0x1180))
  radar = _FakeRadar(
    fw="36802-TLA-A070",
    fd07=bytes(47),
    flash_pages={0xA7000: blob_8[: tool.PAGE_SIZE], 0xA8000: blob_8[tool.PAGE_SIZE : 2 * tool.PAGE_SIZE]},
    heartbeat_timeout_frames=50,
  )
  saved = _survey_only_after_enable(tmp_path, monkeypatch, radar)
  assert saved["incomplete"] is False
  assert {p["page_addr"] for p in saved["pages"]} >= {"0xa7000"}


def test_survey_without_xcp_heartbeat_reproduces_field_failure(tmp_path, monkeypatch):
  # Give the 100 ms health poll time to detect the simulated Panda mode loss
  # before the shorter per-page retry limit can end the survey.
  monkeypatch.setattr(tool.XcpClient, "_heartbeat", lambda self: None)
  radar = _FakeRadar(fw="36802-TLA-A070", fd07=bytes(47), heartbeat_timeout_frames=50)
  with pytest.raises(tool.ParkedCheckError, match="Unexpected Panda safety mode"):
    _survey_only_after_enable(tmp_path, monkeypatch, radar, read_timeout=0.2)
  assert radar.safety_mode == tool.SAFETY_SILENT


def test_survey_stops_on_consecutive_read_failures_with_healthy_panda(tmp_path, monkeypatch):
  # Distinguish unreadable pages from a failed safety gate.
  monkeypatch.setattr(tool, "SURVEY_CTOR_PAGES", tuple(0xA0000 + i * tool.PAGE_SIZE for i in range(10)))
  radar = _FakeRadar(fw="36802-TLA-A070", fd07=bytes(47), drop_upload_from=0xA0000)
  saved = _survey_only_after_enable(tmp_path, monkeypatch, radar)
  assert saved["incomplete"] is True
  assert len(saved["failed_pages"]) == tool.SURVEY_MAX_CONSECUTIVE_FAILED_PAGES
  assert saved["survey_error"]["stopped_early"] is True
  assert saved["survey_error"]["pages_not_tried"] == 10 - tool.SURVEY_MAX_CONSECUTIVE_FAILED_PAGES


def test_pandad_check_matches_process_not_mentions():
  # Real pandad processes seen on a comma 4 (manager python + native binary).
  assert tool._is_pandad_argv(["openpilot.selfdrive.pandad.pandad"])
  assert tool._is_pandad_argv(["./pandad", "3c0013000651333334373931"])
  assert tool._is_pandad_argv(["/usr/bin/python3", "-m", "openpilot.selfdrive.pandad.pandad"])
  # An SSH/shell session whose command text mentions pandad must not block the tool.
  assert not tool._is_pandad_argv(["/bin/bash", "-c", "pgrep -f pandad; python3 enable_bosch_a_xcp.py --status"])
  assert not tool._is_pandad_argv(["/data/tailscale/tailscaled", "be-child", "ssh", "--cmd=cd /x || exit 9\nG=pandad"])
  assert not tool._is_pandad_argv(["python3", "enable_bosch_a_xcp.py", "--status"])
  assert not tool._is_pandad_argv([])


def test_backup_naming_locked_vs_already_unlocked(tmp_path):
  locked = bytes.fromhex("010d271821" + "00" * 43)
  ts, special = tool._save_fd07_backups(tmp_path / "a", radar_fw="36802-TBA-A150", fd07=locked, enable_idx=7)
  assert special.name == "36802-TBA-A150_fd07_factory_original.json" and ts.is_file()
  assert not list((tmp_path / "a").glob("*preexisting_unlocked*"))

  unlocked = bytearray(locked)
  unlocked[7] = 1
  ts, special = tool._save_fd07_backups(tmp_path / "b", radar_fw="36802-TBA-A150", fd07=bytes(unlocked), enable_idx=7)
  assert special.name == "36802-TBA-A150_fd07_preexisting_unlocked.json" and ts.is_file()
  assert not list((tmp_path / "b").glob("*factory_original*"))
  first = special.read_text()
  tool._save_fd07_backups(tmp_path / "b", radar_fw="36802-TBA-A150", fd07=locked, enable_idx=7)  # O_EXCL: never overwritten
  assert special.read_text() == first


def test_enable_on_already_unlocked_radar_writes_preexisting_not_factory(tmp_path):
  unlocked = bytearray.fromhex("010d271821" + "00" * 43)
  unlocked[7] = 1
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=bytes(unlocked), tuple_len=4)
  res = _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert res["wrote_fd07"] is False and radar.nvm_writes == 0  # "already 0x01; skipping NVM write"
  assert res["backup_is_factory"] is False
  assert Path(res["factory_backup_path"]).name.endswith("_fd07_preexisting_unlocked.json")
  assert not list(tmp_path.glob("*factory_original*"))


def test_disable_prints_marker_only_when_xcp_still_answers(tmp_path, monkeypatch, capsys):
  unlocked = bytearray.fromhex("010d271821" + "00" * 43)
  unlocked[7] = 1
  radar = _FakeRadar(fw="36802-TBA-A150", fd07=bytes(unlocked), tuple_len=4)
  _run(radar, ["--disable", "--parked", "--backup-dir", str(tmp_path)])
  assert tool.XCP_STILL_ANSWERS not in capsys.readouterr().out  # clean disable: no marker

  unlocked_again = bytearray(radar.fd07)
  unlocked_again[7] = 1
  radar2 = _FakeRadar(fw="36802-TBA-A150", fd07=bytes(unlocked_again), tuple_len=4)
  monkeypatch.setattr(radar2, "_handle_xcp_frame",
                      lambda pkt: radar2._enqueue(tool.XCP_RX, b"\xff\x05\x01\x08\x00\x08\x01\x01") if pkt[0] == 0xFF else None)
  res = _run(radar2, ["--disable", "--parked", "--backup-dir", str(tmp_path)])
  assert radar2.fd07[7] == 0 and res["xcp_post_connect"] is not None
  assert tool.XCP_STILL_ANSWERS in capsys.readouterr().out

@pytest.mark.parametrize("gear", [[], [_gear_frame(0)] * 4, [_gear_frame(0, 4)], [_gear_frame(0, valid=False)],
                                  [_gear_frame(0), _gear_frame(1, addr=0x1A3)], [(0x191, bytes(8), tool.DEFAULT_BUS)],
                                  [(0x191, _gear_frame(i)[1], tool.DEFAULT_BUS + 1) for i in range(4)]])
def test_no_diagnostics_without_valid_park(tmp_path, gear):
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  radar.gear_frames = gear
  with pytest.raises(tool.ParkedCheckError, match="Park"):
    _run(radar, ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  assert not radar.sent_frames and tool.SAFETY_ALLOUTPUT not in radar.safety_history


@pytest.mark.parametrize("fault", ["speed", "gear", "ignition", "safety_mode"])
def test_last_check_before_write(tmp_path, monkeypatch, fault):
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  save = tool._save_fd07_backups

  def inject(*args, **kwargs):
    paths = save(*args, **kwargs)
    if fault == "speed":
      radar.active_frames = [_speed_frame(1)]
    elif fault == "gear":
      radar.gear_frames = [_gear_frame(0, 4)]
    elif fault == "ignition":
      radar.ignition_line = False
    else:
      radar.safety_mode = tool.SAFETY_SILENT
    return paths

  monkeypatch.setattr(tool, "_save_fd07_backups", inject)
  with pytest.raises(tool.ParkedCheckError):
    _run(radar, ["--enable", "--parked", "--backup-dir", str(tmp_path)])
  assert radar.nvm_writes == 0 and radar.safety_mode == tool.SAFETY_SILENT


@pytest.mark.parametrize("field", ["last_gear", "last_speed"])
def test_stale_parked_evidence_latches_refusal(field):
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  guard = tool.ParkedTransport(radar, tool.DEFAULT_BUS, False)
  guard.check_passive(0.01)
  radar.set_safety_mode(tool.SAFETY_ALLOUTPUT)
  setattr(guard, field, getattr(guard, field) - 1)
  with pytest.raises(tool.ParkedCheckError):
    guard.can_recv()
  with pytest.raises(tool.ParkedCheckError):
    guard.can_send(tool.XCP_TX, bytes(8), tool.DEFAULT_BUS)
  assert not radar.sent_frames


@pytest.mark.parametrize("field", ["schema_version", "original_sha256", "enable_byte_idx", "fd07_len", "enable_byte_val", "radar_fw"])
def test_restore_requires_complete_backup(tmp_path, field):
  path, _ = tool._save_fd07_backups(tmp_path, radar_fw="36802-TNY-A030", fd07=bytes(48), enable_idx=7)
  record = json.loads(path.read_text())
  del record[field]
  path.write_text(json.dumps(record))
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  with pytest.raises(ValueError):
    _run(radar, ["--restore", str(path), "--parked", "--backup-dir", str(tmp_path)])
  assert not radar.sent_frames and not radar.safety_history


@pytest.mark.parametrize("fw,idx", [("36802-TNY-A030", 0), ("36802-TBA-A150", 7), ("36802-TNY-A030", 7)])
def test_restore_rejects_foreign_bytes_firmware_or_invalid_flag(tmp_path, fw, idx):
  payload = bytearray(48)
  payload[idx] = 2 if idx == 7 and fw == "36802-TNY-A030" else 1
  path, _ = tool._save_fd07_backups(tmp_path, radar_fw=fw, fd07=bytes(payload), enable_idx=7)
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  with pytest.raises((RuntimeError, ValueError), match="outside|does not match|enable byte"):
    _run(radar, ["--restore", str(path), "--parked", "--backup-dir", str(tmp_path)])
  assert radar.nvm_writes == 0


@pytest.mark.parametrize("flag", ["--allow-unknown-fw", "--allow-ignition-off", "--no-disconnect"])
def test_bench_overrides_cannot_authorize_writes(tmp_path, flag):
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  with pytest.raises(RuntimeError, match="only permitted"):
    _run(radar, ["--enable", "--parked", flag, "--backup-dir", str(tmp_path)])
  assert not radar.sent_frames


def test_failed_lock_drops_stale_runtime_authorization(tmp_path):
  fw = "36802-TNY-A030"
  radar = _FakeRadar(fw=fw, fd07=bytes(7) + bytes([1]) + bytes(40), fail_write_midway=True)
  radar.gear_frames = [_gear_frame(i, addr=0x1A3) for i in range(4)]
  xcp_auto_setup.write_state(tmp_path, fw=fw, unlocked=True, survey="not_needed")
  with pytest.raises(RuntimeError, match="7f2e72"):
    _run(radar, ["--disable", "--parked", "--backup-dir", str(tmp_path)])
  assert not xcp_auto_setup.unlock_completed(tmp_path)


def test_monitor_stays_live_across_derived_scan_pause(monkeypatch):
  now = [1.0]
  monkeypatch.setattr(tool.time, "monotonic", lambda: now[0])
  monkeypatch.setattr(tool.time, "sleep", lambda delay: now.__setitem__(0, now[0] + delay))
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  guard = tool.ParkedTransport(radar, tool.DEFAULT_BUS, False)
  guard.check_passive(0.35)
  radar.set_safety_mode(tool.SAFETY_ALLOUTPUT)
  guard.check_health()
  guard.wait_parked(0.2)
  guard.can_recv()
  radar.active_frames = []
  with pytest.raises(tool.ParkedCheckError, match="speed"):
    guard.wait_parked(0.2)


def test_corrupt_readback_cannot_publish_success(tmp_path, monkeypatch, capsys):
  radar = _FakeRadar(fw="36802-TNY-A030", fd07=bytes(48))
  send = radar._send_uds_payload

  def corrupt(payload):
    if radar.nvm_writes and payload.startswith(b"\x62\xfd\x07"):
      payload = b"\x62\xfd\x06" + payload[3:]
    send(payload)

  monkeypatch.setattr(radar, "_send_uds_payload", corrupt)
  with pytest.raises(RuntimeError, match="readback mismatch"):
    _run(radar, ["--auto", "--parked", "--backup-dir", str(tmp_path)])
  assert "No automatic rollback" in capsys.readouterr().err
  assert radar.nvm_writes == 1 and not xcp_auto_setup.unlock_completed(tmp_path)
  assert radar.safety_mode == tool.SAFETY_SILENT and radar.session == 1
