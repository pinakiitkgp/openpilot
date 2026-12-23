"""PBM boost preference storage compatible with the upstream device Params library."""

from pathlib import Path

from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.saved_source import read_saved

KEY = "AccelBoost"


class BoostPreferences:
  """Share the Params lock, but keep the PBM-only key outside native clearAll's unknown-key sweep."""

  def __init__(self, params):
    self.params = params
    namespace = Path(params.get_param_path("SetSpeedAssist")).parent
    self.root = namespace.parent
    self.path = self.root / f".pbm-{namespace.name}-{KEY}"

  def get_param_path(self, key):
    return str(self.path) if key == KEY else self.params.get_param_path(key)

  def enabled(self):
    raw, readable = read_saved(self, KEY, 8)
    # Preserve upstream behavior on a fresh install. Unreadable or malformed values disable boost.
    return readable and raw in (None, b"1")


def migrate_accel_boost(params):
  """Import a surviving older PBM setting before manager archives or clears unknown keys."""
  prefs = BoostPreferences(params)
  legacy, readable = read_saved(params, KEY, 8)
  if legacy is None and readable:
    return
  current, valid = read_saved(prefs, KEY, 8)
  if current is not None or not valid:
    return
  result = commit_exact(prefs, key=KEY, max_bytes=8, raw=b"1" if readable and legacy == b"1" else b"0",
                        expected=None, authorized=lambda: True, temp_prefix=".pbm-boost-", lock_root=prefs.root)
  if not result.verified:
    raise OSError("Could not migrate PBM Accel Boost")
