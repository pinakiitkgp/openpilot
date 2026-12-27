"""Derived XCP layouts: store, parked check (with negative controls), logger loading, and the table-FW path."""
import json
import random
from types import SimpleNamespace

import pytest

from openpilot.starpilot.car.honda import xcp_auto_setup, xcp_derived_layout as dl, xcp_radar_logger as lg


def _nn(value):
  """The value, asserted not None (narrows Optional results for the type checker)."""
  assert value is not None
  return value

FW = "36802-ZZZ-A999"
BASE = 0x40030100
LAYOUT = {"array_b_base": BASE, "rec0": BASE + 16, "kin_offset": 16, "lat_offset": 22}
RECONSTRUCTED = {"status": "ok", "array_b_base": hex(BASE), "rec0": hex(BASE + 16), "kin_offset": 16, "lat_offset": 22, "hits": 5}
PAGES = [{"page_addr": 0x31000, "sha256": "ab" * 32, "zlib_b64": "xx", "size": 4096}]


class FakeClock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t

  def sleep(self, s):
    self.t += s


class FakeBank:
  """A bank at `base` with three live slots whose X follows Vx in real (fake) time. Reads anywhere else return `other`."""

  def __init__(self, clock, base=BASE, hdr=16, other=b"\x00"):
    self.clock, self.rec0, self.other = clock, base + hdr, other
    self.live = {3: (6400, 640, 0xE000), 9: (3200, -256, 0xE000), 20: (12800, 0, 0xA000)}  # slot: (X0 raw, Vx raw, flags)

  def __call__(self, addr, size):
    slot, off = divmod(addr - self.rec0, dl.STRIDE)
    if not (0 <= slot < dl.NUM_SLOTS) or slot not in self.live:
      if 0 <= slot < dl.NUM_SLOTS:
        return bytes(size)
      return (self.other * size)[:size]
    x0, vx, flags = self.live[slot]
    x = x0 + int(vx / 256.0 * (self.clock.t - 100.0) * 128)
    if off == 16 and size == 6:
      return x.to_bytes(2, "big", signed=True) + vx.to_bytes(2, "big", signed=True) + bytes(2)
    if off == dl.FLAGS_OFFSET:
      return flags.to_bytes(2, "big")
    if off == 22 and size == 6:
      return bytes(6)
    if off == 2:
      return (50 + int((self.clock.t - 100.0) * 20)).to_bytes(2, "big")
    if off == 6:
      return (0x0400).to_bytes(2, "big")
    return bytes(size)


def _check(read, clock):
  return dl.parked_check(read, LAYOUT, sleep=clock.sleep, clock=clock)


def test_parked_check_passes_on_a_correct_layout():
  c = FakeClock()
  res = _check(FakeBank(c), c)
  assert res["ok"] is True, res
  assert res["live_slots"] == 3


def test_parked_check_negative_control_shifted_base():
  c = FakeClock()
  bank = FakeBank(c)
  shifted = lambda addr, size: bank(addr - 0x100, size)  # noqa: E731  (the layout under test is +0x100 from the real bank)
  res = _check(shifted, c)
  assert res["ok"] is False and res["reason"] == "no_live_slot", res


def test_parked_check_negative_control_random_bytes():
  c = FakeClock()
  for seed in range(20):
    rng = random.Random(seed)
    res = _check(lambda addr, size, rng=rng: bytes(rng.getrandbits(8) for _ in range(size)), c)
    assert res["ok"] is False, (seed, res)


def test_parked_check_negative_control_all_zero_and_failed_reads():
  c = FakeClock()
  assert _check(lambda a, s: bytes(s), c)["reason"] == "no_live_slot"

  def boom(a, s):
    raise RuntimeError("timeout")
  assert _check(boom, c)["reason"] == "read_failure"


def test_parked_check_rejects_x_that_does_not_follow_vx():
  c = FakeClock()
  bank = FakeBank(c)
  bank.live = {3: (6400, 640, 0xE000), 9: (3200, 0, 0xE000)}
  real = bank.__call__

  def frozen(addr, size):  # Vx claims 2.5 m/s but X never moves: kinematically inconsistent
    return real(addr, size) if not (addr - bank.rec0) // dl.STRIDE == 3 else FakeBank(FakeClock(), BASE)(addr, size)
  assert _check(frozen, c)["ok"] is False


def test_write_candidate_only_for_status_ok(tmp_path):
  assert dl.write_candidate(FW, {**RECONSTRUCTED, "status": "low_confidence"}, PAGES, tmp_path) is None
  assert dl.write_candidate(FW, {**RECONSTRUCTED, "status": "no_ram_base_found"}, PAGES, tmp_path) is None
  assert not (tmp_path / dl.SUBDIR).exists()
  doc = _nn(dl.write_candidate(FW, RECONSTRUCTED, PAGES, tmp_path))
  assert doc["status"] == "candidate" and doc["layout"] == LAYOUT
  assert doc["source_pages"] == [{"page_addr": 0x31000, "sha256": "ab" * 32}]
  on_disk = json.loads((tmp_path / dl.SUBDIR / f"{FW}.json").read_text())
  assert on_disk["status"] == "candidate"
  assert dl.load_usable(FW, tmp_path) == (BASE, BASE + 16, 16, 22)


def test_write_candidate_rejects_layout_outside_ram_window(tmp_path):
  assert dl.write_candidate(FW, {**RECONSTRUCTED, "array_b_base": hex(0x20000000), "rec0": hex(0x20000010)}, PAGES, tmp_path) is None


def test_rerun_keeps_progress_but_retries_rejected_parked(tmp_path):
  dl.write_candidate(FW, RECONSTRUCTED, PAGES, tmp_path)
  dl.set_status(FW, dl.VERIFIED, tmp_path)
  assert _nn(dl.write_candidate(FW, RECONSTRUCTED, PAGES, tmp_path))["status"] == "verified"
  dl.set_status(FW, dl.REJECTED_PARKED, tmp_path)
  assert _nn(dl.write_candidate(FW, RECONSTRUCTED, PAGES, tmp_path))["status"] == "candidate"


def test_logger_loads_only_usable_statuses_and_only_without_table_entry(tmp_path, monkeypatch):
  monkeypatch.setattr(xcp_auto_setup, "DIR", tmp_path)
  dl.write_candidate(FW, RECONSTRUCTED, PAGES)
  assert lg._derived_layout(FW) == lg._ArrayBLayout(BASE, BASE + 16, 16, 22)
  dl.set_status(FW, dl.VERIFIED)
  assert lg._derived_layout(FW) is not None
  for st in (dl.REJECTED_PARKED, dl.REJECTED_DRIVE, "bogus"):
    dl.set_status(FW, st)
    assert lg._derived_layout(FW) is None, st
  # a table FW never consults the derived store
  table_fw = next(iter(lg._ARRAY_B_LAYOUT_BY_FW))
  dl.write_candidate(table_fw, {**RECONSTRUCTED, "array_b_base": hex(BASE + 0x1000), "rec0": hex(BASE + 0x1010)}, PAGES)

  class CP:
    carFw = [type("F", (), {"ecu": "fwdRadar", "fwVersion": table_fw.encode()})()]
    carFingerprint = "HONDA_CIVIC_BOSCH"
  got = lg._resolve_array_b_layout_optional(CP())
  assert got == lg._ARRAY_B_LAYOUT_BY_FW[table_fw]


def test_corrupt_or_foreign_files_fail_closed(tmp_path):
  d = tmp_path / dl.SUBDIR
  d.mkdir()
  (d / f"{FW}.json").write_text("{not json")
  assert dl.load_usable(FW, tmp_path) is None
  (d / f"{FW}.json").write_text(json.dumps({"fw": FW, "status": "candidate", "layout": {**LAYOUT, "kin_offset": 99}}))
  assert dl.load_usable(FW, tmp_path) is None


def test_auto_finish_stores_candidate_and_runs_parked_check(tmp_path, monkeypatch):
  from openpilot.starpilot.car.honda import enable_bosch_a_xcp as tool
  c = FakeClock()
  bank = FakeBank(c)

  class X:
    p = SimpleNamespace(wait_parked=c.sleep, can_recv=list)

    def read_ram(self, addr, n):
      c.sleep(0.001)
      return bank(addr, n)
  enabled = []
  monkeypatch.setattr(tool, "_make_params", lambda: object())
  monkeypatch.setattr(tool, "_car_capable", lambda p: (True, ""))
  monkeypatch.setattr(tool, "_auto_enable_toggles", lambda p: enabled.append(1))
  monkeypatch.setattr(dl.time, "sleep", c.sleep)
  monkeypatch.setattr(dl.time, "monotonic", c)
  info = {}
  survey = {"reconstructed": RECONSTRUCTED, "pages": PAGES}
  tool._auto_derive_layout(survey, radar_fw=FW, xcp=X(), backup_dir=tmp_path, auto_info=info)
  assert dl.status(FW, tmp_path) == "candidate" and info["parked_check"]["ok"] and enabled == [1]

  # fail: a bank that is not there -> rejected_parked, toggles untouched
  bad = X()
  bad.read_ram = lambda addr, n: bytes(n)
  (tmp_path / dl.SUBDIR / f"{FW}.json").unlink()
  enabled.clear()
  tool._auto_derive_layout(survey, radar_fw=FW, xcp=bad, backup_dir=tmp_path, auto_info={})
  assert dl.status(FW, tmp_path) == "rejected_parked" and enabled == []
  assert dl.load_usable(FW, tmp_path) is None

  # low_confidence survey: nothing stored
  (tmp_path / dl.SUBDIR / f"{FW}.json").unlink()
  tool._auto_derive_layout({"reconstructed": {**RECONSTRUCTED, "status": "low_confidence"}, "pages": PAGES},
                           radar_fw=FW, xcp=bad, backup_dir=tmp_path, auto_info={})
  assert not (tmp_path / dl.SUBDIR / f"{FW}.json").exists()


def test_ram_read_window_is_enforced():
  from openpilot.starpilot.car.honda import enable_bosch_a_xcp as tool
  ok = bytes([0xF4, 6, 0, 0]) + (0x40030100).to_bytes(4, "big")
  assert tool.validate_xcp_cto(ok) == ok
  for addr in (0x4002FFF8, 0x4003BFFC, 0x20000000):
    with pytest.raises(ValueError):
      tool.validate_xcp_cto(bytes([0xF4, 6, 0, 0]) + addr.to_bytes(4, "big"))


# ---------------------------------------------------------------- drive verifier and the feature gate

def _target(d=20.0, v=-1.0, y=0.0, **kw):
  return {"dRel_m": d, "vRel_mps": v, "yRel_m": y, "fw_stage": "measured", "ghost": False, "kin_age_ms": 20.0, **kw}


def _candidate(tmp_path, **kw):
  dl.write_candidate(FW, RECONSTRUCTED, PAGES, tmp_path)
  return dl.DriveVerifier(FW, tmp_path, **kw)


def _drive(v, seconds, *, lead=(20.0, -1.0), xcp=(20.0, -1.0), t0=1000.0, hz=20):
  """Feed `seconds` of frames; the lead is refreshed on every frame."""
  t = t0
  for _ in range(int(seconds * hz)):
    t += 1.0 / hz
    v.on_lead(t, lead)
    v.observe(t, [_target(*xcp)] if xcp is not None else [])
  return t


def test_xcp_primary_uses_only_xcp_fields():
  assert dl.xcp_primary([_target(30.0), _target(15.0), _target(10.0, y=3.0), _target(5.0, ghost=True), _target(6.0, fw_stage="coasting")]) == (15.0, -1.0)
  assert dl.xcp_primary([_target(10.0, kin_age_ms=500.0)]) is None
  assert dl.xcp_primary([]) is None


def test_agreement_thresholds():
  assert dl.agrees((20.0, 0.0), (21.4, 0.9))
  assert not dl.agrees((20.0, 0.0), (21.6, 0.0))
  assert dl.agrees((40.0, 0.0), (38.1, 0.0))  # 5% of 38 m is 1.9 m, above the 1.5 m floor
  assert not dl.agrees((40.0, 0.0), (37.9, 0.0))
  assert not dl.agrees((20.0, 0.0), (20.0, 1.2))


def test_promotes_after_enough_matched_time_over_two_drives(tmp_path):
  v = _candidate(tmp_path, drive_id="route-1")
  _drive(v, 400)
  assert dl.status(FW, tmp_path) == "candidate"
  assert dl.load_usable(FW, tmp_path) is not None
  v.flush()
  v2 = dl.DriveVerifier(FW, tmp_path, drive_id="route-2")  # second drive resumes the first one's progress
  assert v2.drives == 1 and 395 < v2.matched_s < 405
  _drive(v2, 205)
  assert dl.status(FW, tmp_path) == "verified"


def test_restarted_xcpd_in_same_drive_is_not_a_second_drive(tmp_path):
  # M1: same drive id (route) across an xcpd restart counts once; no drive id never counts; a new id counts.
  v = _candidate(tmp_path, drive_id="route-1")
  t = _drive(v, 250)
  assert v.drives == 1
  v.flush()
  v2 = dl.DriveVerifier(FW, tmp_path, drive_id="route-1")  # xcpd restarted within the drive
  assert v2.drives == 1
  _drive(v2, 250, t0=t)
  assert v2.drives == 1
  v2.flush()
  v3 = dl.DriveVerifier(FW, tmp_path)  # drive id unknown
  _drive(v3, 250)
  assert v3.drives == 1
  v3.flush()
  v4 = dl.DriveVerifier(FW, tmp_path, drive_id="route-2")
  _drive(v4, 250)
  assert v4.drives == 2


def test_loggerd_and_xcpd_restart_in_one_session_is_one_drive(tmp_path):
  # Codex: two route ids, 300 s of agreement each, but one ignition session id: must not promote.
  sid = "a" * 32
  v = _candidate(tmp_path, drive_id=sid)
  _drive(v, 300)
  v.flush()
  v2 = dl.DriveVerifier(FW, tmp_path, drive_id=sid)
  _drive(v2, 300)
  v2.flush()
  assert v2.drives == 1 and dl.status(FW, tmp_path) == "candidate"
  v3 = dl.DriveVerifier(FW, tmp_path, drive_id="b" * 32)  # a new ignition cycle counts
  _drive(v3, 100)
  assert v3.drives == 2 and dl.status(FW, tmp_path) == "verified"


def test_one_long_drive_is_not_enough(tmp_path):
  v = _candidate(tmp_path, drive_id="route-1")
  _drive(v, 900)
  assert v.matched_s >= dl.VERIFY_PROMOTE_MATCHED_S and v.drives == 1
  assert dl.status(FW, tmp_path) == "candidate"


def test_rejects_on_disagreement_after_300s(tmp_path):
  v = _candidate(tmp_path)
  _drive(v, 250, xcp=(20.0, -1.0), lead=(25.0, -1.0))
  assert dl.status(FW, tmp_path) == "candidate"  # under 300 s: no verdict yet
  _drive(v, 100, xcp=(20.0, -1.0), lead=(25.0, -1.0), t0=2000.0)
  assert dl.status(FW, tmp_path) == "rejected_drive"
  assert dl.load_usable(FW, tmp_path) is None  # the logger stops using it


def test_between_thresholds_neither_promotes_nor_rejects(tmp_path):
  v = _candidate(tmp_path)
  t = 1000.0
  for i in range(int(700 * 20)):  # 90% agreement over 700 s
    t += 0.05
    v.on_lead(t, (20.0, -1.0))
    v.observe(t, [_target(20.0 if i % 10 else 26.0, -1.0)])
  assert v.matched_s > 600 and 0.8 <= v.agree_frac < 0.95
  assert dl.status(FW, tmp_path) == "candidate"


def test_no_credit_without_both_leads_stale_lead_or_far_range(tmp_path):
  v = _candidate(tmp_path)
  _drive(v, 30, xcp=None)
  _drive(v, 30, lead=None, t0=2000.0)
  assert v.matched_s == 0.0
  t = 3000.0
  v.on_lead(t, (20.0, -1.0))
  for _ in range(40):  # radarState stops arriving: its last lead goes stale after 0.25 s
    t += 0.05
    v.observe(t, [_target()])
  assert v.matched_s <= dl.VERIFY_LEAD_MAX_AGE_S + 0.2  # 40 frames fed, only ~6 inside the age limit
  before = v.matched_s
  _drive(v, 20, xcp=(60.0, 0.0), lead=(60.0, 0.0), t0=4000.0)
  assert v.matched_s == before


def test_persist_is_throttled_and_atomic_and_flushed_at_drive_end(tmp_path):
  writes = []
  v = _candidate(tmp_path, now=lambda: writes.append(1) or 5.0)
  writes.clear()
  _drive(v, 25)  # 25 s of frames: first write after the first matched frame, then one every 10 s
  assert 2 <= len(writes) <= 4, len(writes)
  mid = json.loads((tmp_path / dl.SUBDIR / f"{FW}.json").read_text())["verification"]["matched_s"]
  assert 0 < mid < 25
  v.flush()
  end = json.loads((tmp_path / dl.SUBDIR / f"{FW}.json").read_text())["verification"]["matched_s"]
  assert end > mid and abs(end - 25) < 1


def test_verifier_never_writes_over_a_layout_that_changed_underneath(tmp_path):
  v = _candidate(tmp_path)
  dl.set_status(FW, dl.REJECTED_PARKED, tmp_path)
  _drive(v, 30)
  v.flush()
  assert dl.status(FW, tmp_path) == "rejected_parked"


def test_table_fw_and_candidate_never_make_a_verifier_active(tmp_path):
  assert dl.DriveVerifier("36802-NOPE-0000", tmp_path).active is False
  dl.write_candidate(FW, RECONSTRUCTED, PAGES, tmp_path)
  dl.set_status(FW, dl.VERIFIED, tmp_path)
  assert dl.DriveVerifier(FW, tmp_path).active is False


def test_feature_gate_candidate_off_verified_on_table_unaffected(tmp_path, monkeypatch):
  from openpilot.starpilot.car.honda import xcp_radar_assist as assist
  mapped = next(iter(lg._ARRAY_B_LAYOUT_BY_FW))

  class P:
    def get_param_path(self, key=""):
      return str(tmp_path / "params" / key)
  (tmp_path / "params").mkdir()
  (tmp_path / "params" / assist.KEY).write_bytes(b"1")
  state = tmp_path / "state"
  state.mkdir()
  xcp_auto_setup.write_state(state, fw=FW, unlocked=True, survey="done")
  assert xcp_auto_setup.unlock_completed(state)  # xcpd (shadow) keeps running
  assert xcp_auto_setup.fw_verified_for_features(state) is False  # no layout at all
  dl.write_candidate(FW, RECONSTRUCTED, PAGES, state)
  assert xcp_auto_setup.fw_verified_for_features(state) is False
  for st in (dl.REJECTED_PARKED, dl.REJECTED_DRIVE):
    dl.set_status(FW, st, state)
    assert xcp_auto_setup.fw_verified_for_features(state) is False
  dl.set_status(FW, dl.VERIFIED, state)
  assert xcp_auto_setup.fw_verified_for_features(state) is True
  xcp_auto_setup.write_state(state, fw=mapped, unlocked=True, survey="not_needed")
  assert xcp_auto_setup.fw_verified_for_features(state) is True  # table FW needs no derived layout
  # the runtime gate itself, through lead_policy_enabled (DIR is redirected like production's /data path)
  monkeypatch.setattr(xcp_auto_setup, "DIR", state)
  xcp_auto_setup.write_state(state, fw=FW, unlocked=True, survey="done")
  dl.set_status(FW, dl.CANDIDATE, state)
  cp = SimpleNamespace(carFw=[SimpleNamespace(ecu="fwdRadar", fwVersion=FW.encode())])
  assert assist._toggle_on(P(), cp) is False
  dl.set_status(FW, dl.VERIFIED, state)
  assert assist._toggle_on(P(), cp) is True


def test_ui_text_shows_progress_and_rejection(tmp_path):
  assert dl.ui_message(FW, tmp_path) is None
  dl.write_candidate(FW, RECONSTRUCTED, PAGES, tmp_path)
  assert _nn(dl.ui_message(FW, tmp_path)).startswith("Verifying radar map: 0/10 min")
  v = dl.DriveVerifier(FW, tmp_path)
  _drive(v, 250)
  v.flush()
  assert _nn(dl.ui_message(FW, tmp_path)).startswith("Verifying radar map: 4/10 min")
  dl.set_status(FW, dl.REJECTED_DRIVE, tmp_path)
  assert "couldn't be verified" in _nn(dl.ui_message(FW, tmp_path)) and "survey" in _nn(dl.ui_message(FW, tmp_path))
  xcp_auto_setup.write_state(tmp_path, fw=FW, unlocked=True, survey="done")
  assert xcp_auto_setup.locked_message(tmp_path) == dl.ui_message(FW, tmp_path)
  assert xcp_auto_setup.locked_message(tmp_path / "none") == xcp_auto_setup.LOCKED_MESSAGE
