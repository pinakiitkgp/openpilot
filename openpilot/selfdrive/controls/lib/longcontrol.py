import math
from collections import deque
import numpy as np
from opendbc.car.honda import pbm_long
from opendbc.car.honda.values import HondaFlags
from openpilot.nrdr.features.longitudinal.pbm_tuning import load_tune
from openpilot.nrdr.features.longitudinal.longitudinal_stopping import compute_stopping_accel
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.drive_tune = None
    if pbm_long.enabled(CP) and not pbm_long.standard_enabled(CP):
      self.drive_tune = load_tune(pbm_long.Mode.MVL if CP.flags & HondaFlags.MVL_LONGITUDINAL else pbm_long.Mode.BOSCH_A)
    self.pbm_stop = pbm_long.enabled(CP) and not (CP.flags & HondaFlags.MVL_LONGITUDINAL)
    self.drel_window = deque(maxlen=10)
    self.drel_filtered = math.inf

  def _filter_drel(self, drel) -> float:
    if drel is None or not math.isfinite(drel):
      self.drel_window.clear()
      self.drel_filtered = math.inf
      return self.drel_filtered

    self.drel_window.append(float(drel))
    rolling_minimum = min(self.drel_window)
    if not math.isfinite(self.drel_filtered):
      self.drel_filtered = rolling_minimum
    else:
      self.drel_filtered += 0.3 * (rolling_minimum - self.drel_filtered)
    return self.drel_filtered

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits, pitch=math.nan, drel=None):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    if self.pbm_stop:
      self._filter_drel(drel if active else None)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if self.drive_tune is not None:
        tune = self.drive_tune
        stop = tune.stopping
        if self.pbm_stop and stop["l2_enable"] >= .5:
          output_accel = compute_stopping_accel(output_accel, tune.stop_accel, tune.stopping_decel_rate, CS.vEgo,
                                                tune.v_ego_stopping, stop["hold_accel"], stop["phase_switch_v"],
                                                stop["proximity_scale_m"], stop["pitch_margin"], self.drel_filtered, pitch)
        elif output_accel > tune.stop_accel:
          output_accel = min(output_accel, 0.) - tune.stopping_decel_rate * DT_CTRL
      elif self.pbm_stop:
        output_accel = compute_stopping_accel(output_accel, self.CP.stopAccel, 0.3, CS.vEgo, 0.5,
                                              -0.6, 0.15, 8.0, 1.0, self.drel_filtered, pitch)
      elif output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
