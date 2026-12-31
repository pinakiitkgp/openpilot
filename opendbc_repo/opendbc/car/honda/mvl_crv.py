"""CR-V Bosch subset of NRDR MVL (opendbc fe5e3163). Runs at 50 Hz."""
import copy
import math

import numpy as np

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.pid import PIDController
from opendbc.car.honda.bosch_longitudinal import get_honda_bosch_wind_brake_mps2

LongCtrlState = structs.CarControl.Actuators.LongControlState


class MvlCrv:
  def __init__(self, cp, params):
    self.CP = cp
    self.params = copy.copy(params)
    self.params.BOSCH_GAS_LOOKUP_BP = [0., 2.]
    self.params.BOSCH_GAS_LOOKUP_V = [0, 1600]
    self.brake_pid = PIDController(k_p=0., k_i=1., pos_limit=0., neg_limit=-2., rate=50)
    self.last_applied_brake = self.bosch_last_gas = self.pitch = 0.
    self.adaptive = None
    self.fork = False
    self.steer_angles = None
    self.set_factors(1., 1.)

  def set_factors(self, gas, wind, alpha=0.):
    self.gasfactor = self.gasfactor_before_gasmax = gas
    self.windfactor = self.windfactor_before_gasmax = self.windfactor_before_brake = wind
    self.gasalpha = alpha

  def observe_torque(self, cs, torque):
    # MVL Boston opendbc f0013e2: diagnostic only, sampled at 100 Hz in 5 mph bands.
    # Never use torque thresholds for the rack-angle controller.
    if (self.steer_angles is None or not cs.canValid or cs.canTimeout or cs.steeringPressed or
        cs.steerFaultTemporary or cs.steerFaultPermanent or not all(map(math.isfinite, (torque, cs.vEgo, cs.steeringAngleDeg)))):
      return
    index = max(1, min(12, round(cs.vEgo * CV.MS_TO_MPH / 5.))) - 1
    value = self.steer_angles[index]
    if abs(torque) > .9 and value > abs(cs.steeringAngleDeg):
      self.steer_angles[index] = max(.01, value / 1.001)
    elif abs(torque) < .9 and value < abs(cs.steeringAngleDeg):
      self.steer_angles[index] = min(540., value * 1.001)

  def observe_orientation(self, orientation):
    if len(orientation) == 3 and math.isfinite(orientation[1]):
      self.pitch = orientation[1]

  def update(self, CC, CS, accel, now_nanos=None):
    if not CC.longActive:
      if self.adaptive is not None:
        self.adaptive.reset_window()
      self.brake_pid.reset()
      self.last_applied_brake = self.bosch_last_gas = 0.
      return 0., 0., 0., False
    actuators = CC.actuators
    hill_brake = math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY
    wind_brake_ms2 = get_honda_bosch_wind_brake_mps2(CS.out.vEgo)
    if (accel < 1e-3) and (CS.out.vEgo < 3.0) and not (-1e-3 < CS.out.vEgo < 1e-3):
      brake_addon = self.brake_pid.update(error = accel - CS.out.aEgo, speed = CS.out.vEgo)
      targetaccel = min(accel,accel + brake_addon)
    else:
      if self.brake_pid.i < 0.0:
        self.brake_pid.i = min(0.0, self.brake_pid.i + 0.02) # release 1m/s2 @ 50hz
      else:
        self.brake_pid.reset()
      targetaccel = min(accel,accel + self.brake_pid.i)
    if actuators.longControlState == LongCtrlState.stopping:  # simulate the old stoppingDecelRate of 0.1 m/s^2/s @ 50hz
      targetaccel = min(0., max(targetaccel, self.last_applied_brake - 0.002))
    self.last_applied_brake = targetaccel
    self.accel = float(np.clip(targetaccel, self.params.BOSCH_ACCEL_MIN, self.params.BOSCH_ACCEL_MAX))
    if self.adaptive is not None:
      gas_pedal_force = self.accel + wind_brake_ms2 + hill_brake
    else:
      gas_pedal_force = targetaccel + wind_brake_ms2 * self.windfactor + hill_brake + self.gasalpha

    # Only one learner owns the gas map per drive.
    if self.adaptive is None and actuators.longControlState == LongCtrlState.pid and not (CS.out.gasPressed or CS.out.brakePressed):
      gas_error = accel - CS.out.aEgo
      learn_speed = 50
      if gas_error != 0.0 and gas_pedal_force > 0:
        self.gasfactor = np.clip(self.gasfactor + gas_error / learn_speed * gas_pedal_force, 0.01, 3.0)
      # The newer fork learns offset only while requesting actual propulsion.
      if -0.5 < gas_pedal_force - self.gasalpha < 0.1 and CS.out.vEgo > 1.0 and (not self.fork or gas_pedal_force > 0.):
        self.gasalpha = float(np.clip(self.gasalpha + gas_error / learn_speed / 10.0, 0.0, 0.4))
      if gas_error != 0.0 and (not CS.out.brakePressed) and (CS.out.vEgo > 0.0):
        wind_learn_speed = 1000
        wind_adjust = 1 + wind_brake_ms2 / wind_learn_speed
        self.windfactor = np.clip(self.windfactor * (wind_adjust if (gas_error > 0) else 1.0/wind_adjust), 0.1, 3.0)
      if gas_pedal_force <= 0.0: # don't reduce windfactor while braking, allow increases
        self.windfactor = max(self.windfactor, self.windfactor_before_brake)
      else:
        self.windfactor_before_brake = self.windfactor
      if gas_pedal_force >= self.params.BOSCH_ACCEL_MAX: # don't increase gasfactor nor windfactor at accel max, allow decreases
        self.gasfactor = min(self.gasfactor, self.gasfactor_before_gasmax)
        self.windfactor = min(self.windfactor, self.windfactor_before_gasmax)
      else:
        self.gasfactor_before_gasmax = self.gasfactor
        self.windfactor_before_gasmax = self.windfactor
    lookup = (self.adaptive.lookup(gas_pedal_force, wind_brake_ms2, 0., CS.out.vEgo) if self.adaptive is not None
              else gas_pedal_force * self.gasfactor)
    requested = float(np.interp(lookup, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))

    # limit gas ramp to 60 units per frame, matches stock.  Higher sometimes causes powertrain to ignore gas command.
    max_gas = max(60, self.bosch_last_gas + 60)
    self.gas = min(requested, max_gas)
    braking = gas_pedal_force < 0. or actuators.longControlState == LongCtrlState.stopping
    if self.adaptive is not None:
      if braking:
        self.gas = 0.
      self.adaptive.observe(now_nanos, CC, CS.out, self.accel, gas_pedal_force, wind_brake_ms2, 0.,
                            self.gas, requested, self.params.BOSCH_GAS_LOOKUP_V[-1], braking)
    self.bosch_last_gas = self.gas
    return self.accel, self.gas, gas_pedal_force, braking
