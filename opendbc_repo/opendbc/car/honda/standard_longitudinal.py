"""NRDR Standard for the classic Bosch CR-V, adapted from nrdr/opendbc fe5e316."""
import math

import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, structs
from opendbc.car.honda.bosch_longitudinal import get_honda_bosch_wind_brake_mps2
from opendbc.sunnypilot.car.honda.longitudinal import LEARN_VERSION, LongGasLearner

LongCtrlState = structs.CarControl.Actuators.LongControlState
# NRDR Standard has a zero-force gas threshold. Bosch-A uses a different map.
GAS_BP = (0., 2.)
GAS_VALUES = (0., 1600.)
GAS_RISE_PER_FRAME = 60.
STOPPING_DECEL_RATE = 0.1


class StandardLongitudinal:
  def __init__(self, cp, params):
    self.fingerprint = str(cp.carFingerprint)
    self.params = params
    self.learning = False
    self.learner = LongGasLearner(1., 1., self.fingerprint)
    self.pitch = 0.
    self.last_gas = 0.
    self.last_accel = 0.

  def load_calibration(self, state):
    if not isinstance(state, dict) or state.get("fingerprint") != self.fingerprint or state.get("version") != LEARN_VERSION:
      return
    values = [state.get(k) for k in ("gas", "wind", "alpha")]
    if not all(type(x) in (int, float) and lo <= x <= hi for x, (lo, hi) in
               zip(values, ((0.6, 1.6), (0.6, 1.6), (0., 0.4)), strict=True)):
      return
    gas, wind, alpha = values
    self.learner = LongGasLearner(gas, wind, self.fingerprint, alpha)

  def calibration(self):
    return {"version": LEARN_VERSION, "fingerprint": self.fingerprint,
            "gas": float(self.learner.raw_gasfactor), "wind": float(self.learner.raw_windfactor),
            "alpha": float(self.learner.gasalpha)}

  def observe_orientation(self, orientation):
    if len(orientation) == 3 and math.isfinite(orientation[1]):
      self.pitch = orientation[1]
    else:
      self.pitch = 0.

  def update(self, CC, CS, accel, now_nanos=None):
    """Run at 50 Hz. Keep ACCEL_COMMAND separate from the compensated pedal force."""
    state = CC.actuators.longControlState
    cs = CS.out
    if not CC.longActive or not math.isfinite(accel):
      self.last_gas = self.last_accel = 0.
      self.learner.disengage()
      return 0., 0., 0., None

    stopping = state == LongCtrlState.stopping
    target = float(np.clip(accel, self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))
    if stopping:
      target = min(0., max(target, self.last_accel - STOPPING_DECEL_RATE * 2 * DT_CTRL))
    self.last_accel = target

    speed_valid = math.isfinite(cs.vEgo)
    wind = get_honda_bosch_wind_brake_mps2(cs.vEgo) if speed_valid else 0.
    hill = math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY
    learner = self.learner
    force = target + wind * learner.windfactor + hill + learner.gasalpha
    if self.learning:
      learner.update(
        accel_cmd=accel, a_ego=cs.aEgo, gas_pedal_force=force, wind_brake_ms2=wind,
        long_active=CC.longActive, long_pid=state == LongCtrlState.pid and speed_valid and math.isfinite(cs.aEgo),
        gas_pressed=cs.gasPressed, brake_pressed=cs.brakePressed,
        v_ego=cs.vEgo, at_standstill=cs.vEgo <= 0., pitch=self.pitch, brake_addon=0.,
        at_accel_max=force >= self.params.BOSCH_ACCEL_MAX,
      )

    gas = float(np.interp(force * learner.gasfactor, GAS_BP, GAS_VALUES))
    # Ramp from the last transmitted positive command. No accumulated gas through a stop.
    self.last_gas = 0. if stopping else min(gas, self.last_gas + GAS_RISE_PER_FRAME)
    return target, self.last_gas, force, None
