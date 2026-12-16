import json
import math
import os

from opendbc.car.honda.crv_gas_learner import DEFAULT_ALPHA, DEFAULT_GAS, DEFAULT_WIND
from openpilot.common.utils import atomic_write
from openpilot.starpilot.car.honda.bcan_turn_signals import _flag

# Records which learner version the saved Honda gas/wind factors belong to (ns used /data/honda_learner_meta.json;
# a separate file so ns's record cannot vouch for factors learned under star7's math).
LEARNER_META_PATH = "/data/star7_honda_gas_learner.json"


def _meta_matches(path, version):
  try:
    with open(path) as f:
      return json.load(f).get("version") == version
  except (OSError, ValueError, AttributeError):
    return False


# Version 2: anchored min_gas lookup + orthogonal lag-aligned (gas, wind, alpha) learning.
# Deliberately separate from v1 so factors learned under the old unanchored lookup + unlagged wind loop are dropped once.
CRV_FACTORS_PATH = "/data/star7_crv5g_delayed_v2.json"


def _read_crv_factors(path):
  # Restore all three together. A missing or incomplete file falls back to the
  # original calibration, never the separate PR #228 trial.
  try:
    with open(path) as f:
      data = json.load(f)
    values = data["gas"], data["wind"], data["alpha"]
    if all(type(v) in (float, int) and math.isfinite(v) for v in values):
      return values
  except (OSError, ValueError, KeyError, TypeError, OverflowError):
    pass
  return None


class BoschLearningParams:
  def __init__(self, params, owner, meta_path=LEARNER_META_PATH, *, crv_path=CRV_FACTORS_PATH):
    self.params = params
    self.owner = owner
    self.crv_path = crv_path if getattr(owner, "crv_learner", None) is not None else None
    factors = []
    for key in ("HondaGasFactorParams", "HondaWindFactorParams"):
      try:
        value = float(params.get(key, return_default=True))
        if not math.isfinite(value):
          value = 1.0
      except (TypeError, ValueError, OverflowError, RuntimeError):
        value = 1.0
      factors.append(value)
    version = getattr(owner, "learner_version", None)
    if version is not None and not _meta_matches(meta_path, version):
      # Saved factors came from different learner math: start this learner from its start value once and record it.
      start_gas = float(getattr(owner, "learner_start_gas", 1.0))
      factors = [start_gas, 1.0]
      params.put("HondaGasFactorParams", start_gas)
      params.put("HondaWindFactorParams", 1.0)
      try:
        tmp = meta_path + ".tmp"
        with open(tmp, "w") as f:
          json.dump({"version": version}, f)
        os.replace(tmp, meta_path)
      except OSError:
        pass
    # Always anchor the bounds to the original calibration, including on restart.
    owner.set_factors(*factors)
    if self.crv_path is not None:
      saved = _read_crv_factors(self.crv_path)
      if saved is None or not owner.restore_crv_factors(*saved):
        owner.restore_crv_factors(DEFAULT_GAS, DEFAULT_WIND, DEFAULT_ALPHA)
    self.saved = self._snapshot()
    # Coast learner estimate (HondaCoastC0/C2/Samples). Read-only here; written only from persist() with the toggle on.
    self.coast_learner = getattr(owner, "coast_learner", None)
    self.coast_saved = None
    if self.coast_learner is not None:
      try:
        stored = (float(params.get("HondaCoastC0", return_default=True)), float(params.get("HondaCoastC2", return_default=True)),
                  int(params.get("HondaCoastSamples", return_default=True)))
      except Exception:  # unregistered key (stale artifact), unreadable or malformed: start from the defaults
        stored = (None, None, None)
      self.coast_learner.load(*stored)
      self.coast_saved = self.coast_learner.state()
    # Launch gain (HondaLaunchGain). Read-only here; written only from persist(); Smooth Launch has no toggle.
    self.launch_learner = getattr(owner, "launch_learner", None)
    self.launch_saved = None
    if self.launch_learner is not None:
      try:
        stored = float(params.get("HondaLaunchGain", return_default=True))
      except Exception:  # unregistered key (stale artifact), unreadable or malformed: start from the default
        stored = None
      self.launch_learner.load(stored)
      self.launch_saved = self.launch_learner.gain

  def _persist_launch(self, frame):
    """Slot 400 of the 6000-frame cycle (1 s after the last coast slot, clear of the factor write at 0); skips unchanged values."""
    if frame < 6000 or frame % 6000 != 400 or self.launch_learner is None:
      return
    gain = self.launch_learner.gain
    if gain == self.launch_saved:
      return
    self.params.put("HondaLaunchGain", gain)
    self.launch_saved = gain

  def _persist_coast(self, frame):
    """One key per call, 100 frames (1 s at 100 Hz) apart, offset from the factor writes; skips unchanged values."""
    if frame < 6000 or not getattr(self.owner, "coast_enabled", False) or self.coast_learner is None or self.coast_saved is None:
      return
    slot = {100: 0, 200: 1, 300: 2}.get(frame % 6000)
    if slot is None:
      return
    key = ("HondaCoastC0", "HondaCoastC2", "HondaCoastSamples")[slot]
    state = self.coast_learner.state()
    if state[slot] == self.coast_saved[slot]:
      return
    self.params.put(key, state[slot])
    saved = list(self.coast_saved)
    saved[slot] = state[slot]
    self.coast_saved = tuple(saved)

  def _snapshot(self):
    pair = self.owner.bosch_gas_factor, self.owner.bosch_wind_factor
    return (*pair, self.owner.gas_alpha) if self.crv_path is not None else pair

  def persist(self, frame):
    self._persist_coast(frame)
    self._persist_launch(frame)
    if frame > 0 and frame % 6000 == 0:
      # Learning only moves while openpilot drives the pedals; skip rewriting unchanged values.
      factors = self._snapshot()
      if factors == self.saved:
        return
      if self.crv_path is not None:
        try:
          with atomic_write(self.crv_path, encoding="utf-8", overwrite=True) as f:
            json.dump({"gas": factors[0], "wind": factors[1], "alpha": factors[2]}, f, allow_nan=False)
        except (OSError, ValueError):
          return  # retry at the next save interval
      else:
        self.params.put("HondaGasFactorParams", factors[0])
        self.params.put("HondaWindFactorParams", factors[1])
      self.saved = factors


class BoschCoastPreference:
  """The saved Coast Before Braking toggle (HondaBoschCoast, default on), applied once at car start; a change applies on the next start."""
  def __init__(self, params, owner):
    try:
      # the registry default is on (params_keys.h); the fallback is only for a key that cannot be read
      self.enabled = _flag(params, "HondaBoschCoast", False)
    except Exception:  # an unregistered key (stale params artifact) must leave the feature off, never stop the car starting
      self.enabled = False
    owner.set_coast(self.enabled)


class BoschLaunchTunePreference:
  """The saved launch-tune toggle (HondaBoschLaunchTune), applied once at car start; takes effect the next start."""
  def __init__(self, params, owner):
    self.enabled = _flag(params, "HondaBoschLaunchTune", False)
    owner.set_launch_tune(self.enabled)
