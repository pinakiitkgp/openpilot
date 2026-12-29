"""Per-drive latch of the manager's xcpd_enabled decision (AlphaHondaXcpRadarAssist)."""
from __future__ import annotations

from types import SimpleNamespace
from typing import Any

from opendbc.car import gen_empty_fingerprint
from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HondaCAR, HondaFlags
from openpilot.starpilot.car.honda.tests.conftest import cp_with_radar_fw
from openpilot.system.manager import process_config

KEY = "AlphaHondaXcpRadarAssist"


def _civic_cp():
  return cp_with_radar_fw(HondaInterface.get_params(HondaCAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False))


class _Params:
  def __init__(self, on):
    self.on = on
    self.raw = _civic_cp().to_bytes()

  def get(self, key):
    assert key == "CarParams"
    return self.raw

  def get_bool(self, key):
    assert key == KEY
    return self.on


def test_xcpd_enabled_latches_per_drive():
  cp = _civic_cp()
  params: Any = _Params(False)
  process_config._xcpd_latch = None
  try:
    assert process_config.xcpd_enabled(True, params, cp) is False
    params.on = True  # flipped mid-drive: unchanged
    assert process_config.xcpd_enabled(True, params, cp) is False
    assert process_config.xcpd_enabled(False, params, cp) is False
    assert process_config.xcpd_enabled(True, params, cp) is True  # next drive picks it up
    params.on = False
    assert process_config.xcpd_enabled(True, params, cp) is True  # Off mid-drive keeps xcpd
    assert process_config.xcpd_enabled(False, params, cp) is False
    assert process_config.xcpd_enabled(True, params, cp) is False
    # An unsupported CP stays False even with the param On.
    params.on = True
    process_config.xcpd_enabled(False, params, cp)
    radarless = SimpleNamespace(brand="honda", flags=int(HondaFlags.BOSCH | HondaFlags.BOSCH_RADARLESS), passive=False)
    assert process_config.xcpd_enabled(True, params, radarless) is False
  finally:
    process_config._xcpd_latch = None


def test_xcpd_starts_once_carparams_arrive():
  # First onroad tick: manager's carParams is still the empty default; xcpd must start once the real CP shows up.
  params: Any = _Params(True)
  process_config._xcpd_latch = None
  try:
    empty = SimpleNamespace(brand="", flags=0, passive=False)
    assert process_config.xcpd_enabled(True, params, empty) is False
    params.on = False  # mid-drive flip after the latch: ignored
    assert process_config.xcpd_enabled(True, params, _civic_cp()) is True
  finally:
    process_config._xcpd_latch = None


def test_xcpd_stays_off_when_connected_radar_fw_differs_from_unlock_state():
  # H1: the unlock state belongs to another car's radar (device moved): fail closed, and no radar FW yet = not started yet.
  params: Any = _Params(True)
  process_config._xcpd_latch = None
  try:
    other = cp_with_radar_fw(_civic_cp(), "36802-OTHER-0000")
    params.raw = other.to_bytes()
    assert process_config.xcpd_enabled(True, params, other) is False
    assert process_config.xcpd_enabled(True, params, _civic_cp()) is False  # decided (off) for this drive, like the toggle
    assert process_config.xcpd_enabled(False, params, _civic_cp()) is False
    params.raw = _civic_cp().to_bytes()
    no_fw = HondaInterface.get_params(HondaCAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], True, False, False)
    assert process_config.xcpd_enabled(True, params, no_fw) is False  # no radar FW in carFw yet: not decided, not started
    assert process_config.xcpd_enabled(True, params, _civic_cp()) is True  # decided once a radar FW is there
  finally:
    process_config._xcpd_latch = None


def test_previous_drive_cannot_decide_next_radar_session():
  params: Any = _Params(True)
  matching = _civic_cp()
  other = cp_with_radar_fw(_civic_cp(), "36802-OTHER-0000")
  for old, new, expected in ((other, matching, True), (matching, other, False)):
    process_config.xcpd_enabled(False, params, old)
    for missing in (None, b"bad"):
      params.raw = missing
      assert not process_config.xcpd_enabled(True, params, old)
    params.raw = new.to_bytes()
    assert not process_config.xcpd_enabled(True, params, old)
    assert process_config.xcpd_enabled(True, params, new) is expected
    assert not process_config.xcpd_enabled(True, params, old)
    process_config.xcpd_enabled(False, params, new)
