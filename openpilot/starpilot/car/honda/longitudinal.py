import json
import math
import os

from openpilot.common.utils import atomic_write
from openpilot.starpilot.car.honda.bcan_turn_signals import _flag

# Records which learner version the saved Honda gas/wind factors belong to (ns used /data/honda_learner_meta.json;
# a separate file so ns's record cannot vouch for factors learned under star7's math).
LEARNER_META_PATH = "/data/star7_honda_gas_learner.json"
CRV_TRIAL_FACTORS_PATH = "/data/star7_crv5g_pr228_gas_learner.json"


def _meta_matches(path, version):
  try:
    with open(path) as f:
      return json.load(f).get("version") == version
  except (OSError, ValueError, AttributeError):
    return False


class BoschLearningParams:
  def __init__(self, params, owner, meta_path=LEARNER_META_PATH, *, crv_trial_path=CRV_TRIAL_FACTORS_PATH):
    self.params = params
    self.owner = owner
    self.crv_trial_path = crv_trial_path if getattr(owner, "crv_gas_learner", False) is True else None
    factors = self._load_trial_factors() if self.crv_trial_path is not None else self._load_legacy_factors(meta_path)
    owner.set_factors(*factors)
    self.saved = (owner.bosch_gas_factor, owner.bosch_wind_factor)

  def _load_trial_factors(self):
    try:
      with open(self.crv_trial_path) as f:
        data = json.load(f)
      factors = (data["gas"], data["wind"])
      if data["version"] == self.owner.learner_version and all(type(v) in (float, int) and math.isfinite(v) for v in factors):
        return factors
    except (OSError, ValueError, KeyError, TypeError, OverflowError):
      pass
    return self.owner.learner_start_gas, 1.0

  def _load_legacy_factors(self, meta_path):
    factors = []
    for key in ("HondaGasFactorParams", "HondaWindFactorParams"):
      try:
        value = float(self.params.get(key, return_default=True))
        if not math.isfinite(value):
          value = 1.0
      except (TypeError, ValueError, OverflowError, RuntimeError):
        value = 1.0
      factors.append(value)
    version = getattr(self.owner, "learner_version", None)
    if version is not None and not _meta_matches(meta_path, version):
      # Saved factors came from different learner math: start this learner from 1.0 once and record it.
      factors = [1.0, 1.0]
      self.params.put("HondaGasFactorParams", 1.0)
      self.params.put("HondaWindFactorParams", 1.0)
      try:
        tmp = meta_path + ".tmp"
        with open(tmp, "w") as f:
          json.dump({"version": version}, f)
        os.replace(tmp, meta_path)
      except OSError:
        pass
    return factors

  def persist(self, frame):
    if frame > 0 and frame % 6000 == 0:
      # Learning only moves while openpilot drives the pedals; skip rewriting unchanged values.
      factors = (self.owner.bosch_gas_factor, self.owner.bosch_wind_factor)
      if factors == self.saved:
        return
      if self.crv_trial_path is not None:
        try:
          with atomic_write(self.crv_trial_path, encoding="utf-8", overwrite=True) as f:
            json.dump({"version": self.owner.learner_version, "gas": factors[0], "wind": factors[1]}, f)
        except OSError:
          return
      else:
        self.params.put("HondaGasFactorParams", factors[0])
        self.params.put("HondaWindFactorParams", factors[1])
      self.saved = factors


class BoschLaunchTunePreference:
  """The saved launch-tune toggle (HondaBoschLaunchTune), applied once at car start; takes effect the next start."""
  def __init__(self, params, owner):
    self.enabled = _flag(params, "HondaBoschLaunchTune", False)
    owner.set_launch_tune(self.enabled)
