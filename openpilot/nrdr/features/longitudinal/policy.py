"""Vehicle-scoped authorization for NRDR longitudinal behavior.

This is deliberately not inferred from persisted tuning values: a device can
move between cars. Non-Honda support requires an explicit, reviewed car profile
and regression tests before adding its exact (brand, fingerprint) pair below.
"""

from opendbc.car.honda import pbm_long
from opendbc.car.honda.values import HondaFlags


def mvl_longitudinal_enabled(CP) -> bool:
  return pbm_long.enabled(CP) and bool(CP.flags & HondaFlags.MVL_LONGITUDINAL)


def nrdr_longitudinal_enabled(CP) -> bool:
  return pbm_long.enabled(CP)


def longitudinal_personality(personality, nrdr_enabled: bool) -> int:
  """Keep baseline cars in their three-personality domain, including stale Econ.

  Econ maps to Relaxed (the baseline's longest following distance). Invalid
  values use Standard. Never wrap a stale fourth setting into Aggressive.
  """
  value = getattr(personality, "raw", personality)
  if isinstance(value, bool) or not isinstance(value, int) or value not in range(4):
    return 1
  return value if nrdr_enabled else min(value, 2)
