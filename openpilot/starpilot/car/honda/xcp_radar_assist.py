"""Opt-in gate for fusing Bosch-A XCP Array B kinematics into radard."""

from openpilot.starpilot.car.honda.xcp_auto_setup import runtime_unlocked
from openpilot.starpilot.saved_source import read_saved

KEY = "AlphaHondaXcpRadarAssist"
LABEL = "XCP Radar Assist (Bosch-A)"
REASON = (
  "If this row shows Locked: go to Vehicle Settings > Set up XCP automatically while parked with ignition ON " +
  "and Drive Mode set to Offroad. That one-time setup backs up your radar setting, unlocks XCP, and enables this toggle. " +
  "XCP is a diagnostic protocol the Bosch radar unit speaks. Through it we read the radar's own " +
  "tracking of the car ahead at 20 Hz: its range, closing speed, and acceleration. Normally " +
  "openpilot only sees the object list the camera publishes. " +
  "On: reads XCP in its own process and blends the radar's own range and speed into verified radar tracks. " +
  "It also applies the lead rules tuned on a 10th-gen Accord. The radar's speed is used only while it is fresh " +
  "and from a range that matches the camera. A short hold covers a pairing that drops. A dropped in-lane lead " +
  "is kept for up to 2 s. A lead the model also sees is picked up early. A camera speed that both the model " +
  "and the radar contradict is voted down. Off: no XCP reads at all. Applies on the next drive."
)


def capability(cp, params=None) -> tuple | None:
  """Return a stable vehicle capability binding when XCP Radar Assist is supported, else None."""
  if cp is None:
    return None
  try:
    from opendbc.car.honda.bosch_a_radar import VERIFIED_BOSCH_A_CARS
    if (
      cp.brand != "honda"
      or cp.carFingerprint not in VERIFIED_BOSCH_A_CARS
      or cp.radarUnavailable
      or cp.notCar
      or cp.passive
      or cp.dashcamOnly
    ):
      return None
    if params is not None:
      release, readable = read_saved(params, "IsReleaseBranch", 8)
      if not readable or release not in (None, b"0"):
        return None
    return (
      str(cp.carFingerprint),
      str(cp.brand),
      int(cp.flags),
      int(cp.alternativeExperience),
      bool(cp.openpilotLongitudinalControl),
      bool(cp.pcmCruise),
      bool(cp.radarUnavailable),
    )
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return None


def _toggle_on(params, cp=None) -> bool:
  """Fail-closed: the saved toggle is on (default ON: no saved file = on, exact b'1' = on, anything else = off) AND the
  XCP auto-unlock completed AND the radar FW is verified AND it is the radar connected now (cp.carFw; no cp = off).
  Default on never enables anything on a car that has not unlocked."""
  if params is None:
    return False
  try:
    raw, readable = read_saved(params, KEY, 8)
  except (OSError, TypeError, ValueError, AttributeError):
    return False
  # Callers (radard, the logger) read this once per session start, so the state-file read here is not in a hot loop.
  return bool(readable and raw in (None, b"1") and runtime_unlocked(cp))


def enabled(params, cp) -> bool:
  """Fail-closed runtime gate: a supported non-release vehicle, toggle on (default on) and XCP unlocked and verified."""
  if params is None or capability(cp, params) is None:
    return False
  return _toggle_on(params, cp)


# Deprecated 2026-12-18: the former separate "XCP Lead Policy" setting. Its behavior (radar.py XCP_LEAD_POLICY: the R1-R6 speed
# rules, lead tweaks, Bosch hold, early confirm, lead vote) now follows the one combined toggle above. The key stays registered
# in params_keys.h so old params files do not break, but nothing reads or writes it any more.
LEAD_POLICY_KEY = "HondaXcpLeadPolicy"


def lead_policy_enabled(params, cp=None) -> bool:
  """Lead-policy behavior follows the combined XCP Radar Assist toggle (same gates as enabled()). Pass cp for the car check."""
  if cp is None:  # no connected radar FW to match: off, before any saved-toggle or state-file read
    return False
  return enabled(params, cp)


# Anchor-only lead selection (radar.py XCP_ANCHOR_ONLY): Beta, on top of XCP Radar Assist (the lead policy follows that toggle).
# Read file-level (read_saved). Default ON (no saved file = on, exact b"1" = on, anything else or unreadable = off), like XCP Radar
# Assist; it only acts when XCP Radar Assist is on, which needs the XCP unlock. radard reads it once at start-up.
ANCHOR_ONLY_KEY = "HondaXcpAnchorOnly"
ANCHOR_ONLY_LABEL = "XCP Anchor-Only Mode (Beta)"
ANCHOR_ONLY_REASON = (
  "Needs XCP Radar Assist on. Limits radar lead selection to XCP-anchored tracks so unanchored camera-bank " +
  "tracks fall back to vision, with a 1 s kinematic hold bounded by camera speed when pairing drops. Applies on the next drive."
)


def anchor_only_enabled(params) -> bool:
  """Default on: true when no setting is saved or it is exactly b'1'; anything else, or an unreadable file, is off."""
  if params is None:
    return False
  try:
    raw, readable = read_saved(params, ANCHOR_ONLY_KEY, 8)
  except (OSError, TypeError, ValueError, AttributeError):
    return False
  return bool(readable and raw in (None, b"1"))
