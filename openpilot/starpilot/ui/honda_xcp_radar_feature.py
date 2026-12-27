from collections.abc import Callable
from dataclasses import replace

from openpilot.starpilot.car.honda import xcp_auto_setup
from openpilot.starpilot.car.honda.xcp_radar_assist import (
  ANCHOR_ONLY_KEY,
  ANCHOR_ONLY_LABEL,
  ANCHOR_ONLY_REASON,
)
from openpilot.starpilot.car.honda.xcp_radar_assist import capability as assist_capability
from openpilot.starpilot.car.honda.xcpd_toggle import KEY, LABEL, REASON, capability
from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.saved_source import read_saved
from openpilot.starpilot.ui.feature_settings_state import FeatureRow


class HondaXcpRadarFeature:
  def __init__(self, owner, *, galaxy: Callable[[], bool]):
    self.owner = owner
    self.galaxy = galaxy
    self.directory = xcp_auto_setup.DIR

  def capability(self):
    # The comma's own screen and Galaxy for the connected car. Never a saved vehicle edited in Galaxy: setup acts on the connected radar.
    if not (self.galaxy() or getattr(self.owner, "on_device", False)):
      return None
    return capability(self.owner.vehicle_params(), self.owner.params)

  def rows(self):
    binding = self.capability()
    if binding is None:
      return ()
    # Vehicle page: the setup button first, the lock button once unlocked, then the one toggle (locked until unlocked).
    result = xcp_auto_setup.read_result(self.directory)  # read once per refresh, shared by every helper below
    if not self.galaxy():  # on the comma: the setup button only while XCP still needs it, then just the toggles
      if self._features_unlocked():
        return self._toggle_rows(binding)
      return (self._device_setup_row(binding, result), *self._toggle_rows(binding))
    lock_rows = self._lock_rows(binding, result)
    return (self._setup_row(binding, result, lock_shown=bool(lock_rows)), *lock_rows, *self._toggle_rows(binding))

  def toggle_rows(self):
    """Just the toggle, for the page where they originally lived (Galaxy driving profiles)."""
    binding = self.capability()
    return () if binding is None else self._toggle_rows(binding)

  def _toggle_rows(self, binding):
    return (
      self._row(KEY, LABEL, REASON, binding),
      self._row(ANCHOR_ONLY_KEY, ANCHOR_ONLY_LABEL, ANCHOR_ONLY_REASON, binding),
    )

  def _setup_status(self, result=None):
    cp = self.owner.vehicle_params()
    try:
      fw = xcp_auto_setup.cp_radar_fw(cp)
    except (AttributeError, TypeError):
      fw = None
    capable = assist_capability(cp, self.owner.params) is not None
    return xcp_auto_setup.button_status(fw, capable, self.directory, result)

  def _setup_row(self, binding, result=None, lock_shown=True):
    available, value, reason = self._setup_status(result)
    # A successful Lock hides the Lock row; the Setup row then keeps showing the last lock's headline and log.
    actions = "setup" if lock_shown else ("setup", "lock")
    return FeatureRow(
      xcp_auto_setup.KEY,
      xcp_auto_setup.LABEL,
      value,
      capability=binding,
      vehicle_fingerprint=self.owner.vehicle_fingerprint(),
      available=available and self.owner.authority("preferences"),
      reason=reason,
      **xcp_auto_setup.run_view(self.directory, actions, result),
    )

  def _device_setup_row(self, binding, result=None):
    """The setup button on the comma's screen, which has no progress bar or headline: a failed run's reason goes in the text."""
    row = self._setup_row(binding, result)
    if row.available and row.headline is not None and row.headline[0] != "ok":
      row = replace(row, reason=row.headline[1])
    return row

  def _lock_status(self, result=None):
    capable = assist_capability(self.owner.vehicle_params(), self.owner.params) is not None
    return xcp_auto_setup.lock_button_status(capable, self.directory, result)

  def _lock_rows(self, binding, result=None):
    status = self._lock_status(result)
    if status is None:
      return ()
    available, value, reason = status
    return (FeatureRow(
      xcp_auto_setup.LOCK_KEY,
      xcp_auto_setup.LOCK_LABEL,
      value,
      capability=binding,
      vehicle_fingerprint=self.owner.vehicle_fingerprint(),
      available=available and self.owner.authority("preferences"),
      reason=reason,
      **xcp_auto_setup.run_view(self.directory, "lock", result),
    ),)

  def apply_lock(self, request):
    """Confirmed press: only writes the lock request file. The manager runs --disable, and only while offroad."""
    if request.key != xcp_auto_setup.LOCK_KEY or request.value != "confirm" or request.dependencies or request.related_source is not None:
      return False
    if not (self.owner.authority("preferences") and request.capability == self.capability() and
            bool(request.vehicle_fingerprint) and request.vehicle_fingerprint == self.owner.vehicle_fingerprint()):
      return False
    status = self._lock_status()
    if status is None or not status[0]:
      return False
    return xcp_auto_setup.write_lock_request(self.directory)

  def apply_setup(self, request):
    """Confirmed press: only writes the request file. The manager runs it, and only while offroad."""
    if request.key != xcp_auto_setup.KEY or request.value != "confirm" or request.dependencies or request.related_source is not None:
      return False
    if not (self.owner.authority("preferences") and request.capability == self.capability() and
            bool(request.vehicle_fingerprint) and request.vehicle_fingerprint == self.owner.vehicle_fingerprint()):
      return False
    if not self._setup_status()[0]:
      return False
    return xcp_auto_setup.write_request(self.directory)

  def _features_unlocked(self):
    # Unlocked by the radar AND (table FW or a derived layout the drive check verified); a candidate stays locked.
    return xcp_auto_setup.features_unlocked(self.directory)

  def _row(self, key, label, reason, binding, default_on=True):
    if not self._features_unlocked():
      # Always visible but locked: a tap opens a confirm dialog with LOCKED_MESSAGE (settings.py) and apply() refuses it.
      return FeatureRow(key, label, xcp_auto_setup.LOCKED_VALUE, capability=binding, vehicle_fingerprint=self.owner.vehicle_fingerprint(),
                        available=self.owner.authority("preferences"), reason=xcp_auto_setup.locked_message(self.directory))
    raw, readable = read_saved(self.owner.params, key, 8)
    valid = readable and raw in (None, b"0", b"1")  # no saved file = the default (On for the assist toggle, Off for anchor-only)
    return (
      FeatureRow(
        key,
        label,
        (("Off" if raw == b"0" else "On") if default_on else ("On" if raw == b"1" else "Off")) if valid else "Invalid saved choice",
        source=raw,
        choices=("Off", "On") if valid else (),
        default_value="On" if default_on else "Off",
        capability=binding,
        vehicle_fingerprint=self.owner.vehicle_fingerprint(),
        available=valid and self.owner.authority("preferences"),
        reason=reason,
      )
    )

  def apply(self, request):
    if (
      not self._features_unlocked()
      or request.key not in (KEY, ANCHOR_ONLY_KEY)
      or request.value not in ("Off", "On")
      or request.expected not in (None, b"0", b"1")
      or request.dependencies
      or request.related_source is not None
      or request.display_unit
      or request.direction
    ):
      return False

    def authorized():
      return (
        self.owner.authority("preferences")
        and request.capability is not None
        and request.capability == self.capability()
        and bool(request.vehicle_fingerprint)
        and request.vehicle_fingerprint == self.owner.vehicle_fingerprint()
      )

    return commit_exact(
      self.owner.params,
      key=request.key,
      max_bytes=8,
      expected=request.expected,
      raw=b"1" if request.value == "On" else b"0",
      authorized=authorized,
      temp_prefix=".honda-xcp-radar-" if request.key == KEY else ".honda-xcp-anchor-",
    ).verified
