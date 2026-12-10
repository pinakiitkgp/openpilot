"""Beta opt-in gate for fusing Bosch-A XCP Array B kinematics into radard."""

from openpilot.starpilot.saved_source import read_saved

KEY = "AlphaHondaXcpRadarAssist"
LABEL = "XCP Radar Assist (Bosch-A) (Beta)"
REASON = (
  "XCP is a diagnostic protocol the Bosch radar unit speaks. Through it we read the radar's own " +
  "tracking data at 20 Hz: Doppler-measured speed and acceleration of the car ahead. Normally " +
  "openpilot only sees the object list the camera publishes. " +
  "On: reads XCP in its own process and blends the radar's own speed and acceleration into " +
  "verified radar tracks. Off: no XCP reads at all. Applies on the next drive."
)


def capability(cp, params=None) -> tuple | None:
  """Return a stable vehicle capability binding when Beta XCP Radar Assist is supported, else None."""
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


def enabled(params, cp) -> bool:
  """Fail-closed runtime gate: True only on a supported non-release vehicle with an exact saved b'1'."""
  if params is None or capability(cp, params) is None:
    return False
  try:
    raw, readable = read_saved(params, KEY, 8)
  except (OSError, TypeError, ValueError):
    return False
  return bool(readable and raw == b"1")
