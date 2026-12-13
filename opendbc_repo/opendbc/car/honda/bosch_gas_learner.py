"""Civic Bosch live gas learner, ported from openpilot-radar ns-bosch-radar-testing (LongGasLearner).

What it adds over the shared star7 learner in bosch_longitudinal.py:
  - learns against the command from 0.5 s ago, not the current one (the gas pedal lags);
  - learns only on quasi-steady commands (|d accel| < 0.3 m/s^3) on flat road (|pitch - 0.013| < 0.02 rad);
  - hard range 0.6-1.6, decays back toward 1.0 at 0.01/min while outside 0.8-1.25;
  - the applied factor follows the learned one through a 7.5 s filter;
  - the gas factor scales the flat-road request only, anchored at the gas-on threshold, and the hill term is added
    on top with a 1.1 gain about the mount's 0.013 rad pitch bias.

Tuned on ns against the Civic gas table [0, 2] -> [0, 1600]. star7 keeps its own Civic table [-0.2, 2] -> [0, 1200] (750 until 2026-12-13)
(Peter's call, 2026-10-22). That pairing has never been driven. Evidence here: static and unit tests only.
The CR-V 5G also uses it, with its own calibration (CRV_CALIB: owner-archive pitch bias, other fields placeholders; see there).
Not ported: the starpilotCarState.gasLearner* log fields (they need cereal changes).

ECON-aware gas slots (2026-12-13): the Civic's ECON button changes the PCM's throttle and CVT behaviour, and one learned
gas factor drifted between modes. The learner now keeps two gas-factor slots, ECON off (the saved one, HondaGasFactorParams)
and ECON on. The wind factor stays shared. On an ECON change (set_econ): the active raw factor goes into its slot, the other
slot's raw value is loaded (a never-learned ECON-on slot starts from the ECON-off value, not 1.0), the applied factor is ramped
to it over ECON_RAMP_S (a snap would step the gas; the 7.5 s filter alone would leave the wrong factor applied for ~15 s), learning
is frozen for ECON_FREEZE_S and the lag deque is cleared so no sample from the old mode reaches the new slot. If ECON never changes
set_econ is a no-op and the learner is bit-identical to before (tests/bosch_gas_learner_frozen_pre_econ.py is the old class).
The ECON-on slot is saved in its own key (HondaGasFactorEconParams, 0.0 = unset); with no valid saved value it is seeded
from the ECON-off value at each start, as before.
Evidence: static + unit tests only. Route replay (163/165) found no resolved ECON gain difference at 15-25 m/s
(k_on/k_off 0.97, CI 0.88-1.07), so the split is protective, not a tuning claim.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL

# Bump when the learner's meaning changes, so saved factors from older math are dropped once.
LEARN_VERSION = 1

LEARNER_DT = 2 * DT_CTRL  # update() runs on the 50 Hz gas frames
LAG_TICKS = 25  # 0.5 s
ACCEL_RATE_THRESH = 0.3  # m/s^3

HARD_LO = 0.6
HARD_HI = 1.6
SOFT_LO = 0.8
SOFT_HI = 1.25
DECAY_PER_TICK = 0.01 / 60.0 * LEARNER_DT

FACTOR_FILTER_RC = 7.5
FACTOR_FILTER_ALPHA = LEARNER_DT / (FACTOR_FILTER_RC + LEARNER_DT)

ECON_FREEZE_S = 2.0  # no learning for this long after an ECON change
ECON_FREEZE_TICKS = int(round(ECON_FREEZE_S / LEARNER_DT))
ECON_RAMP_S = 1.0  # the applied gas factor moves to the new slot's value over this long
ECON_RAMP_TICKS = int(round(ECON_RAMP_S / LEARNER_DT))

ECON_SAVED_LO = 0.3  # lowest saved ECON-on value accepted (the lowest gas floor of any calibration); below this = unset

PITCH_DEADBAND = 0.02  # rad
CIVIC_PITCH_BIAS = 0.013  # rad; this device mount, 18/18 ns routes
CIVIC_HILL_GAS_GAIN = 1.1  # ns: offline fit said 1.2, shipped 1.1 after the hill sim doubled crest overshoot at 1.2
CIVIC_GAS_LEARN_SPEED = 150.0  # the Civic gas pedal reacts slowly
WIND_LEARN_SPEED = 1000.0


@dataclass(frozen=True)
class GasLearnerCalib:
  pitch_bias: float
  hill_gain: float
  gas_learn_speed: float
  guard_lookup_saturation: bool  # also block factor rise while the gas table (force * factor) is already saturated
  gas_hard_lo: float = HARD_LO  # gas factor floor (wind factor keeps HARD_LO)
  start_gasfactor: float = 1.0  # gas factor a fresh or version-reset learner starts from


CIVIC_CALIB = GasLearnerCalib(CIVIC_PITCH_BIAS, CIVIC_HILL_GAS_GAIN, CIVIC_GAS_LEARN_SPEED, False)
# CR-V 5G: pitch_bias 0.021 rad (+1.2 deg) is the owner's (Aaron's) residual pitch, median over 7 archived routes on
# GPS-level straight sections (range +0.9..+1.5 deg; reference 0000000b--bac47fd92c seg 11 33-48 s: pitch +1.31 deg,
# GPS grade -0.02/-0.10 deg). Not yet confirmed by two opposite-direction passes over one stretch. Full-route replay
# (0000008e, 0000008f, all engaged stretches): bias 0 / 0.013 / 0.021 end 8e at factor 0.80 / 0.71 / 0.66 and pin 8f
# at the 0.6 floor for all three; the 1.6 clamp is never hit. Logged gas implies an effective factor ~0.3 on this car,
# so the 0.6 floor (or the [-0.2,2]->[0,1600] table) may be wrong for the CR-V. Floor and start are therefore 0.3 on
# the CR-V (owner's call, 2026-12-11). Replay with floor 0.3 seeded near the logged value: gas MAE 102->54 (8e) and
# 79->42 (8f), mean gas bias +87/+78 -> -4/-10; 8f still sits on 0.3 5% of the time. Whether the table, not the
# factor, is what is off: UNRESOLVED. A 0.3 floor lets a bad learned value cut gas by 70% (hill shortfall risk).
# Report: docs/replays/2026-12-11-crv-gas-learner-fullroute.md.
# hill_gain 1.0 means the hill term matches the legacy path; learn speed 150 as the Civic (no lag-free 50).
# Evidence: static + open-loop replay only.
CRV_PITCH_BIAS = 0.021  # rad
CRV_CALIB = GasLearnerCalib(CRV_PITCH_BIAS, 1.0, 150.0, True, gas_hard_lo=0.3, start_gasfactor=0.3)


def safe_clamp(v: float, lo: float = HARD_LO) -> float:
  if not math.isfinite(v):
    return 1.0
  return float(np.clip(v, lo, HARD_HI))


def decay_toward_nominal(v: float) -> float:
  if v < SOFT_LO or v > SOFT_HI:
    v = min(1.0, v + DECAY_PER_TICK) if v < 1.0 else max(1.0, v - DECAY_PER_TICK)
  return v


def gas_lookup_accel(gas_pedal_force: float, hill_brake: float, gasfactor: float, min_gas: float,
                     calib: GasLearnerCalib = CIVIC_CALIB) -> float:
  """Input to the gas table. The factor scales the flat-road offset from the gas-on threshold; the hill term is
  added unscaled, with the Civic hill gain about the pitch bias so flat-road gas is unchanged."""
  hill_level = math.sin(calib.pitch_bias) * ACCELERATION_DUE_TO_GRAVITY
  return ((gas_pedal_force - hill_brake - min_gas) * gasfactor + min_gas + hill_brake +
          (calib.hill_gain - 1.0) * (hill_brake - hill_level))


class CivicGasLearner:
  def __init__(self, gasfactor: float = 1.0, windfactor: float = 1.0, calib: GasLearnerCalib = CIVIC_CALIB):
    self.calib = calib
    self.load(gasfactor, windfactor)
    self._accel_deque: deque = deque(maxlen=LAG_TICKS + 1)
    self._was_engaged = False
    self.learning = False
    self.last_gas_error = 0.0

  def load(self, gasfactor: float, windfactor: float, econ_gas: float | None = None):
    """Saved values start both the learned and the applied factor, so there is no startup transient.
    econ_gas is the saved ECON-on slot; None, non-finite or outside HARD_LO..HARD_HI means unset (seeded from the off slot)."""
    self.raw_gasfactor = self.gasfactor = safe_clamp(gasfactor, self.calib.gas_hard_lo)
    self.econ_on = False  # a load is a (re)start: the saved value is the ECON-off slot
    self._econ_slot_off = self.raw_gasfactor  # stored raw value of the ECON-off slot while ECON is on
    # ECON-on slot's stored raw value; None = never learned, seeded from off on first use
    self._econ_slot_on = None if econ_gas is None or not math.isfinite(econ_gas) or not (ECON_SAVED_LO <= econ_gas <= HARD_HI) \
      else safe_clamp(econ_gas, self.calib.gas_hard_lo)
    self._freeze_ticks = 0
    self._ramp_ticks = 0
    self.raw_windfactor = self.windfactor = safe_clamp(windfactor)
    self.gasfactor_before_maxgas = self.raw_gasfactor
    self.windfactor_before_maxgas = self.raw_windfactor
    self.windfactor_before_brake = self.raw_windfactor

  @property
  def off_gasfactor(self) -> float:
    """Raw gas factor of the ECON-off slot (what gets saved), whichever slot is active."""
    return self._econ_slot_off if self.econ_on else self.raw_gasfactor

  @property
  def econ_gasfactor(self) -> float | None:
    """Raw gas factor of the ECON-on slot (what gets saved), whichever slot is active; None if it was never learned or loaded."""
    return self.raw_gasfactor if self.econ_on else self._econ_slot_on

  def set_econ(self, econ_on: bool):
    """Switch gas-factor slot on an ECON change; a no-op when the state is unchanged."""
    econ_on = bool(econ_on)
    if econ_on == self.econ_on:
      return
    if self.econ_on:
      self._econ_slot_on = self.raw_gasfactor
      new = self._econ_slot_off
    else:
      self._econ_slot_off = self.raw_gasfactor
      new = self._econ_slot_on if self._econ_slot_on is not None else self.raw_gasfactor
    self.econ_on = econ_on
    self.raw_gasfactor = self.gasfactor_before_maxgas = safe_clamp(new, self.calib.gas_hard_lo)
    self._ramp_ticks = ECON_RAMP_TICKS
    self._freeze_ticks = ECON_FREEZE_TICKS
    self._accel_deque.clear()

  def _reset_deque(self, accel_cmd: float):
    self._accel_deque.clear()
    self._accel_deque.extend([accel_cmd] * (LAG_TICKS + 1))

  def update(self, accel_cmd: float, a_ego: float, gas_pedal_force: float, wind_brake_ms2: float, engaged: bool,
             gas_pressed: bool, brake_pressed: bool, v_ego: float, pitch: float, at_accel_max: bool):
    self.learning = False
    frozen = self._freeze_ticks > 0
    if frozen:
      self._freeze_ticks -= 1
    if (engaged and not self._was_engaged) or gas_pressed:
      self._reset_deque(accel_cmd)
    self._was_engaged = engaged
    self._accel_deque.append(accel_cmd)

    if engaged and not gas_pressed and not brake_pressed and v_ego > 0.0 and len(self._accel_deque) == LAG_TICKS + 1 and not frozen:
      lagged = self._accel_deque[0]
      quasi_steady = abs(self._accel_deque[-1] - lagged) / (LAG_TICKS * LEARNER_DT) < ACCEL_RATE_THRESH
      if quasi_steady and abs(pitch - self.calib.pitch_bias) < PITCH_DEADBAND:
        self.learning = True
        gas_error = lagged - a_ego
        self.last_gas_error = float(gas_error)
        if gas_error != 0.0 and gas_pedal_force > 0.0:
          self.raw_gasfactor = float(np.clip(self.raw_gasfactor + gas_error / self.calib.gas_learn_speed * gas_pedal_force,
                                             self.calib.gas_hard_lo, HARD_HI))
        if gas_error != 0.0:
          wind_adjust = 1.0 + wind_brake_ms2 / WIND_LEARN_SPEED
          self.raw_windfactor = float(np.clip(self.raw_windfactor * (wind_adjust if gas_error > 0.0 else 1.0 / wind_adjust),
                                              HARD_LO, HARD_HI))

    # Anti-windup: braking never lowers the wind factor; at the accel limit neither factor may rise.
    if gas_pedal_force <= 0.0:
      self.raw_windfactor = max(self.raw_windfactor, self.windfactor_before_brake)
    else:
      self.windfactor_before_brake = self.raw_windfactor
    if at_accel_max:
      self.raw_gasfactor = max(self.calib.gas_hard_lo, min(self.raw_gasfactor, self.gasfactor_before_maxgas) - DECAY_PER_TICK)
      self.raw_windfactor = min(self.raw_windfactor, self.windfactor_before_maxgas)
    else:
      self.gasfactor_before_maxgas = self.raw_gasfactor
      self.windfactor_before_maxgas = self.raw_windfactor

    if not math.isfinite(self.raw_gasfactor):
      self.raw_gasfactor = self.gasfactor_before_maxgas = 1.0
    if not math.isfinite(self.raw_windfactor):
      self.raw_windfactor = self.windfactor_before_maxgas = self.windfactor_before_brake = 1.0

    self.raw_gasfactor = safe_clamp(decay_toward_nominal(self.raw_gasfactor), self.calib.gas_hard_lo)
    self.raw_windfactor = safe_clamp(decay_toward_nominal(self.raw_windfactor))

    if self._ramp_ticks > 0:  # ECON slot change: linear approach to the new slot's value
      self.gasfactor += (self.raw_gasfactor - self.gasfactor) / self._ramp_ticks
      self._ramp_ticks -= 1
    else:
      self.gasfactor = FACTOR_FILTER_ALPHA * self.raw_gasfactor + (1.0 - FACTOR_FILTER_ALPHA) * self.gasfactor
    self.windfactor = FACTOR_FILTER_ALPHA * self.raw_windfactor + (1.0 - FACTOR_FILTER_ALPHA) * self.windfactor
    if not math.isfinite(self.gasfactor):
      self.gasfactor = 1.0
    if not math.isfinite(self.windfactor):
      self.windfactor = 1.0
    return self.gasfactor, self.windfactor
