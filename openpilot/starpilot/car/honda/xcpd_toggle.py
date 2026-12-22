"""Capability and start condition for running the Bosch-A XCP radar reader (xcpd) as its own process.

There is one user-facing toggle, AlphaHondaXcpRadarAssist ("XCP Radar Assist (Bosch-A)"). On starts xcpd and lets radard
fuse; Off runs neither. xcpd's capability (excluding radarless and CAN FD) gates the combined row.
"""

from openpilot.starpilot.car.honda.xcp_radar_assist import KEY, LABEL, REASON, capability as _assist_capability

# AlphaHondaXcpDaemon is deprecated and ignored: it stays in params_keys.h (no native rebuild) but nothing reads it
# and no UI row exposes it. The combined toggle KEY above is the only switch.
DEPRECATED_DAEMON_KEY = "AlphaHondaXcpDaemon"

__all__ = ["KEY", "LABEL", "REASON", "DEPRECATED_DAEMON_KEY", "capability", "enabled"]


def enabled(params) -> bool:
  """xcpd start condition: the combined toggle is On. (Car checks are done by the caller.)"""
  return bool(params.get_bool(KEY))


def capability(cp, params=None) -> tuple | None:
  """Same Bosch-A car set as XCP Radar Assist, additionally excluding radarless and CAN FD Honda Bosch."""
  binding = _assist_capability(cp, params)
  if binding is None:
    return None
  try:
    from opendbc.car.honda.values import HondaFlags
    if int(cp.flags) & int(HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD):
      return None
  except (AttributeError, TypeError, ValueError, OverflowError):
    return None
  return binding
