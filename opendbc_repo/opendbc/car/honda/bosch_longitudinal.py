import math

import numpy as np

from opendbc.car import ACCEL_MAX_TAKEOFF, ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, structs
from opendbc.car.honda.bosch_a_radar import VERIFIED_BOSCH_A_CARS
from opendbc.car.common.pid import PIDController
from opendbc.car.honda.bosch_gas_alpha import ALPHA_MAX, ALPHA_MIN, GasAlphaStore
from opendbc.car.honda.bosch_launch import LaunchGainLearner, LaunchWindow
from opendbc.car.honda.brake_onset import BrakeOnsetCompensation
from opendbc.car.honda.bosch_low_speed_brake import LowSpeedBrakeAssist
from opendbc.car.honda import odyssey_gas_response
from opendbc.car.honda.bosch_gas_learner import CIVIC_CALIB, ODYSSEY_CALIB, CivicGasLearner, LEARN_VERSION, gas_lookup_accel
from opendbc.car.honda.crv_gas_learner import CrvGasLearner, Sample
from opendbc.car.honda.values import CAR, HondaFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState
# Cars on the ns live gas learner, each with its own calibration; every other car keeps the shared learner.
GAS_LEARNER_CALIB = {CAR.HONDA_CIVIC_BOSCH: CIVIC_CALIB, CAR.HONDA_ODYSSEY_5G_MMR: ODYSSEY_CALIB}

# Insight wind-learner tuning on the shared learner (the Insight is NOT on the ns learner above: that would swap its whole
# learning law, lookup and factor range). Evidence: replay + limited road evidence, one 5.2 h drive by the Insight user.
# Wind factor: it drifted 1.0 -> 2.36 on that drive (compensation for the hill bias and the gas-map offset, not real wind;
# pinning it to 1.0 would under-supply gas in replay). Bounded here to [0.5, 1.5] and learned 3x slower: the step is
# 1 + wind_brake / speed, so a LARGER speed is a slower learner. The decrease ratchet (braking never lowers the wind factor)
# is unchanged; the clip bounds it. Cars not listed keep speed 1000 (RDX 100) and the clip [0.1, 3.0] exactly.
WIND_LEARN_TUNE = {CAR.HONDA_INSIGHT: (3000.0, 0.5, 1.5)}  # (learn speed, wind factor lo, hi)

BOSCH_BRAKE_FORCE_ON = -0.12
BOSCH_BRAKE_FORCE_RELEASE = -0.02
# Bosch-A stop-and-go brake cycling, measured on the Civic (STATUS 263/265, route 0000001f--39b2448f7d). At 2-4 m/s with a command of
# -0.1..-0.3 the brake request toggled 15-25 times a minute: brake-on cut the gas from ~30-40 to 0, and every release
# jumped the gas straight to the 60-unit cap. Replay of this class on 1f's logged command, open loop, 50 Hz, with
# long-control drops resetting it, against the old path on the same harness (the state machine reproduces the
# logged BRAKE_REQUEST on 90.4 % of frames; no closed-loop gap or jerk numbers):
#   BOSCH_A_BRAKE_FORCE_ON: brake request only below -0.20, the bottom of the gas lookup, so the band between it and
#     -0.12 coasts with the gas off instead of braking. The only change that cuts toggles: 3.69 -> 3.17 per minute
#     (an earlier sim that ignored long-control drops said 2.11).
#   BOSCH_A_BRAKE_MIN_HOLD_S: once on, the request stays on this long unless the command asks for real acceleration
#     (above BOSCH_A_BRAKE_HOLD_ESCAPE). Holds under 1.5 s 27.6 % -> 16.7 %; the rest are long-control drops and the
#     escape (about 0.2 per minute, each shortening a hold by 0.04-0.4 s).
#   BOSCH_A_RELEASE_GAS_START / _RAMP_S: after a release the gas starts at most at 35 and reaches the lookup over 1 s,
#     instead of the 60 cap. Gas on the release frame 60 -> 35; mean over the first second 121 -> 81.
#   BOSCH_A_LAUNCH_GAS_RAMP_S: a release straight out of stopping (a launch from a stop, not a stop-and-go brake cycle)
#     ramps over 0.5 s instead. Route 0000007c--0ea998a750 16:59 (owner bookmark, "didn't want to move, I tapped the
#     gas"): openpilot released and sent gas 36 -> 232 over 0.8 s with no motion; clean launches on 7c/72/75/76 take
#     0.9-1.7 s from release to motion. Replay cannot model the car's standstill release, so the gain is unmeasured:
#     owner-approved road test 2026-11-03. The brake-cycling releases above keep the 1 s ramp.
# Stopping still forces the request on, and a long-control drop still clears it, exactly as before.
# Runs on every car with the Bosch-A radar harness (bosch_a_harness), owner 2026-10-24: the CR-V 5G is static only.
BOSCH_A_BRAKE_FORCE_ON = -0.20
BOSCH_A_BRAKE_MIN_HOLD_S = 1.5
BOSCH_A_BRAKE_HOLD_ESCAPE = 0.2
BOSCH_A_RELEASE_GAS_START = 35.0
BOSCH_A_RELEASE_GAS_RAMP_S = 1.0
BOSCH_A_LAUNCH_GAS_RAMP_S = 0.24
# Preserve the original release for short stop/go reversals while breaking away promptly on sustained launches.
CRV_LAUNCH_SETTLE_S = 0.06
# Below 1.5 m/s (~3.4 mph), overcome CR-V standstill hold / CVT stall even when rolling gas factor learned low.
CRV_LAUNCH_GAS_FACTOR_MIN = 0.85
CRV_LAUNCH_GAS_V_MAX = 1.5
# Launch tune (Accord + Bosch-A, big-turbo swap; off by default, see set_launch_tune): the learner sees zero
# acceleration through the ~1 s launch dead time and winds the gas factor up 0.29-1.29 inside 3 s of a launch.
# A window opens at a controlled stop and ends FREEZE_S after first motion; inside it the learner is frozen and
# the lookup uses a fixed launch factor. 16 recorded launches: on a normal end the factor
# hand-over keeps the gas step-free; an abort (driver gas/brake, long-control drop) leaves the factors as found.
BOSCH_A_LAUNCH_FREEZE_S = 1.0        # s; the launch window ends this long after vEgo first exceeds BOSCH_A_LAUNCH_MOVE_V
BOSCH_A_LAUNCH_MOVE_V = 0.3          # m/s; the car counts as moving once vEgo first exceeds this
BOSCH_A_LAUNCH_FACTOR = 1.1          # fixed gas factor used by the lookup while the window is open

# Low-speed brake PID and stopping ramp, ported from MVL (mvl-boston opendbc 0112-op-honda): 741ecc6bf (squash),
# c5138a28a (k_i 0.5 -> 1.0), 34ff44694 (error uses the accel before the PID), 87cbbd552 (stopping ramp via
# last_applied_brake), 770d31735 (stopping flag requires accel <= 0). Static and unit-test evidence only.
BOSCH_BRAKE_PID_V_MAX = 3.0
BOSCH_BRAKE_PID_RELEASE = 0.02          # per 50 Hz frame, MVL "release 1 m/s2 @ 50 Hz"
BOSCH_STOPPING_DECEL_RATE = 0.1         # m/s^2 per s; MVL 0.002 per 50 Hz frame
# Gas-alpha learner (see bosch_gas_alpha.py for the MVL mapping). Window is relative to the gas-on threshold.
GAS_ALPHA_WINDOW_LO = -0.5
GAS_ALPHA_WINDOW_HI = 0.1
GAS_ALPHA_MIN_SPEED = 1.0

CLASSIC_BOSCH_CARS = frozenset((
  CAR.HONDA_NBOX_2G,
  CAR.HONDA_ACCORD,
  CAR.HONDA_CIVIC_BOSCH,
  CAR.HONDA_CIVIC_BOSCH_DIESEL,
  CAR.HONDA_CIVIC_2022,
  CAR.HONDA_CRV_5G,
  CAR.HONDA_CRV_HYBRID,
  CAR.HONDA_HRV_3G,
  CAR.HONDA_CITY_7G,
  CAR.ACURA_RDX_3G,
  CAR.ACURA_RDX_3G_MMR,
  CAR.HONDA_INSIGHT,
  CAR.HONDA_E,
  CAR.HONDA_E_ADVANCE,
  CAR.ACURA_MDX_4G,
  CAR.HONDA_ODYSSEY_5G_MMR,
  CAR.ACURA_TLX_2G,
  CAR.HONDA_FIT_4G,
  CAR.ACURA_INTEGRA,
  CAR.ACURA_ADX,
))
HONDA_BOSCH_RADARLESS = frozenset((
  CAR.HONDA_CIVIC_2022,
  CAR.HONDA_HRV_3G,
  CAR.HONDA_CITY_7G,
  CAR.HONDA_FIT_4G,
  CAR.ACURA_INTEGRA,
  CAR.ACURA_ADX,
))

def update_honda_bosch_braking(braking: bool, gas_pedal_force: float, stopping: bool, long_active: bool) -> bool:
  if not long_active:
    return False
  if stopping:
    return True
  if braking:
    return gas_pedal_force <= BOSCH_BRAKE_FORCE_RELEASE
  return gas_pedal_force < BOSCH_BRAKE_FORCE_ON

class BoschABrakeEdge:
  """Bosch-A harness brake request with a deeper on threshold, a minimum hold and a gas ramp after release."""
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.braking = False
    self.hold_s = 0.0
    self.release_s = math.inf
    self.stopping = False
    self.ramp_s = BOSCH_A_RELEASE_GAS_RAMP_S
    self.limited = False  # read-only: the last limit_gas call lowered the gas (the launch learner reads it)

  def update(self, gas_pedal_force: float, stopping: bool, long_active: bool) -> bool:
    if not long_active:
      self.reset()
      return False
    was_braking = self.braking
    was_stopping = self.stopping
    self.stopping = stopping
    if stopping:
      self.braking = True
    elif self.braking:
      held = self.hold_s < BOSCH_A_BRAKE_MIN_HOLD_S and gas_pedal_force <= BOSCH_A_BRAKE_HOLD_ESCAPE
      self.braking = held or gas_pedal_force <= BOSCH_BRAKE_FORCE_RELEASE
    else:
      self.braking = gas_pedal_force < BOSCH_A_BRAKE_FORCE_ON
    if self.braking:
      self.hold_s = self.hold_s + self.dt if was_braking else 0.0
      self.release_s = math.inf
    else:
      if was_braking:
        self.release_s = 0.0
        self.ramp_s = BOSCH_A_LAUNCH_GAS_RAMP_S if was_stopping else BOSCH_A_RELEASE_GAS_RAMP_S
      else:
        self.release_s += self.dt
    return self.braking

  def limit_gas(self, gas: float) -> float:
    """Gas after a brake release rises from BOSCH_A_RELEASE_GAS_START to the lookup over ramp_s (shorter for a launch)."""
    self.limited = False
    if self.braking or self.release_s >= self.ramp_s - 1e-9 or gas <= BOSCH_A_RELEASE_GAS_START:
      return gas
    self.limited = True
    return BOSCH_A_RELEASE_GAS_START + (gas - BOSCH_A_RELEASE_GAS_START) * self.release_s / self.ramp_s


def get_honda_bosch_wind_brake_mps2(v_ego: float) -> float:
  return float(np.interp(v_ego, [0.0, 13.4, 22.4, 31.3, 40.2], [0.0, 0.049, 0.136, 0.267, 0.441]))


def bosch_a_harness(cp):
  """A verified classic Bosch car running the Bosch-A radar harness (same car gate as BoschARadar)."""
  return (cp.carFingerprint in VERIFIED_BOSCH_A_CARS and not cp.radarUnavailable and
          not cp.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD | HondaFlags.BOSCH_ALT_RADAR))

def qualified(cp):
  return (cp.brand == "honda" and cp.carFingerprint in CLASSIC_BOSCH_CARS and cp.flags & HondaFlags.BOSCH and
          not cp.flags & HondaFlags.BOSCH_CANFD and cp.openpilotLongitudinalControl and
          not cp.passive and not cp.dashcamOnly and not cp.notCar and
          bool(cp.flags & HondaFlags.BOSCH_RADARLESS) == (cp.carFingerprint in HONDA_BOSCH_RADARLESS))


class BoschLongitudinal:
  def __init__(self, cp, params, launch_tune=None):
    if not qualified(cp):
      raise ValueError("Honda road load requires its admitted classic Bosch profile")
    self.CP = cp
    self.params = params
    self.pitch = 0.0
    self.pitch_valid = False
    wind_tune = WIND_LEARN_TUNE.get(cp.carFingerprint)
    self.wind_bounds = (wind_tune[1], wind_tune[2]) if wind_tune is not None else None
    if wind_tune is not None:
      self.wind_learn_speed = wind_tune[0]
    else:
      self.wind_learn_speed = 100.0 if cp.carFingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR) else 1000.0
    self.accel = 0.0
    self.gas = 0.0
    self.bosch_braking = False
    self.bosch_last_gas = 0.0
    # PBM retains the CR-V 5G feedback window and launch ramp.
    calib = GAS_LEARNER_CALIB.get(cp.carFingerprint)
    self.civic_learner = CivicGasLearner(calib=calib) if calib is not None else None
    self.learner_version = LEARN_VERSION if self.civic_learner is not None else None
    # Odyssey 5G MMR only: the gas-response loop trims the gas in counts, so the learner is frozen while it is on
    # (two integrators on the same aEgo error would fight). Every other car keeps learn_enabled = True and no loop.
    self.gas_response = None
    if odyssey_gas_response.ODYSSEY_GAS_RESPONSE_ENABLED and cp.carFingerprint == CAR.HONDA_ODYSSEY_5G_MMR:
      self.gas_response = odyssey_gas_response.OdysseyGasResponse()
      self.civic_learner.learn_enabled = False
    self.learner_start_gas = calib.start_gasfactor if calib is not None else 1.0
    # Bosch-A harness cars only (owner 2026-10-24). The brake_onset.py fit and the edge numbers are from the Civic;
    # on the CR-V 5G they are static only. update() runs every other control frame.
    bosch_a = bosch_a_harness(cp)
    self.crv_learner: CrvGasLearner | None = None
    self.crv_launch_ns: int | None = None
    self.crv_launch_accel = 0.0
    self.brake_onset = BrakeOnsetCompensation(2 * DT_CTRL) if bosch_a else None
    self.brake_edge = BoschABrakeEdge(2 * DT_CTRL) if bosch_a else None
    self.low_speed_brake = LowSpeedBrakeAssist(2 * DT_CTRL) if bosch_a else None
    # Launch tune: freeze the learner through a launch and boost the launch gas. Off until set_launch_tune
    # applies the saved preference (the launch_tune argument is a test override).
    self.launch_tune_enabled = bool(bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD and launch_tune is True)
    self.launch_window_open = False
    self.launch_window_s = 0.0
    self.launch_move_s = None
    # The CR-V 5G's anchored lookup and launch ramp own takeoff. Never layer another gain over them.
    smooth_launch = bosch_a and cp.carFingerprint != CAR.HONDA_CRV_5G
    self.launch_window = LaunchWindow(2 * DT_CTRL) if smooth_launch else None
    self.launch_open = False
    self.launch_learner = LaunchGainLearner() if smooth_launch else None
    # MVL low-speed brake PID. Never on Bosch-A harness cars: BrakeOnsetCompensation / LowSpeedBrakeAssist already own
    # that regime and the two must not stack.
    self.brake_pid = None
    if self.brake_onset is None and self.low_speed_brake is None:
      self.brake_pid = PIDController(k_p=0.0, k_i=1.0, pos_limit=0.0, neg_limit=-2.0, rate=round(1.0 / (2 * DT_CTRL)))
    self.last_applied_brake = 0.0
    self.pre_pid_accel = 0.0
    # Learned zero-gas offset (MVL gasalpha), added to the force before the gas lookup; 0.0 = unchanged behaviour.
    self.gas_alpha_store = GasAlphaStore()
    self.gas_alpha = self.gas_alpha_store.last_saved
    self.set_factors(self.learner_start_gas, 1.0)

  def set_launch_tune(self, enabled: bool):
    """Apply the saved launch-tune preference; the Bosch-A Accord gate stays in this class."""
    self.launch_tune_enabled = bool(enabled and bosch_a_harness(self.CP) and self.CP.carFingerprint == CAR.HONDA_ACCORD)
    if not self.launch_tune_enabled:
      self.launch_window_open = False
      self.launch_window_s = 0.0
      self.launch_move_s = None

  def set_factors(self, gas, wind):
    if self.civic_learner is not None:
      self.civic_learner.load(gas, wind)
      self.bosch_gas_factor = self.civic_learner.raw_gasfactor
      self.bosch_wind_factor = self.civic_learner.raw_windfactor
      return
    self.bosch_gas_factor = float(gas) if math.isfinite(gas) and 0.01 <= gas <= 3.0 else 1.0
    self.bosch_wind_factor = float(wind) if math.isfinite(wind) and 0.1 <= wind <= 5.0 else 1.0
    if self.wind_bounds is not None:
      # a saved factor from before the bound (Insight: up to 2.36) is clipped at load, so the brake ratchet cannot restore it
      self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor, *self.wind_bounds))
    if self.CP.carFingerprint == CAR.HONDA_CRV_5G and bosch_a_harness(self.CP):
      self.crv_learner = CrvGasLearner(self.bosch_gas_factor, self.gas_alpha, self.bosch_wind_factor)
    self._remember_factors()

  def restore_crv_factors(self, gas, wind, alpha) -> bool:
    # Validate against CrvGasLearner's safe physical bounds across restarts.
    if self.crv_learner is not None and self.crv_learner.valid(gas, wind, alpha):
      self.bosch_gas_factor, self.bosch_wind_factor, self.gas_alpha = float(gas), float(wind), float(alpha)
      self.crv_learner.history.clear()
      self._remember_factors()
      return True
    return False

  def _remember_factors(self):
    self.bosch_wind_factor_before_brake = self.bosch_wind_factor
    self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
    self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor

  def observe_orientation(self, orientation):
    self.pitch_valid = len(orientation) == 3 and math.isfinite(orientation[1])
    if self.pitch_valid:
      self.pitch = orientation[1]

  def _update_launch_window(self, stopping: bool, long_active: bool, gas_pressed: bool, brake_pressed: bool, v_ego: float):
    """Launch window: open at a controlled stop, ends FREEZE_S after first motion, or at once on driver input."""
    dt = 2 * DT_CTRL
    if not self.launch_window_open:
      if long_active and (stopping or v_ego < 0.05) and not gas_pressed and not brake_pressed:
        self.launch_window_open = True
        self.launch_window_s = dt
        self.launch_move_s = None
      return
    if v_ego > BOSCH_A_LAUNCH_MOVE_V and self.launch_move_s is None and not stopping:
      # still rolling to a stop in the stopping state is not a launch: the timer starts only once long control pulls away
      self.launch_move_s = 0.0
    elif self.launch_move_s is not None:
      self.launch_move_s += dt
    self.launch_window_s += dt
    normal_end = self.launch_move_s is not None and self.launch_move_s >= BOSCH_A_LAUNCH_FREEZE_S
    ended = normal_end or (not long_active) or gas_pressed or brake_pressed
    if ended:
      # A normal end hands the fixed launch factor to the learner so the lookup (and the gas) has no step; an
      # abort (driver gas/brake, long-control drop) leaves the learned factors exactly as they were.
      if normal_end:
        self.bosch_gas_factor = float(np.clip(BOSCH_A_LAUNCH_FACTOR, 0.1, 3.0))
      self.launch_window_open = False
      self.launch_window_s = 0.0
      self.launch_move_s = None

  def update(self, CC, CS, accel, now_nanos=None):
    actuators = CC.actuators
    hill_brake = math.sin(self.pitch) * ACCELERATION_DUE_TO_GRAVITY
    wind_brake_mps2 = get_honda_bosch_wind_brake_mps2(CS.out.vEgo)
    min_gas = self.params.BOSCH_GAS_LOOKUP_BP[0]
    # upper bound = the panda's 3.5 m/s^2 (StarPilot Faster Takeoffs); without it the planner never asks above BOSCH_ACCEL_MAX
    self.accel = float(np.clip(accel, self.params.BOSCH_ACCEL_MIN, ACCEL_MAX_TAKEOFF))
    target = self.accel
    if self.brake_onset is not None:
      self.accel = self.brake_onset.update(self.accel, active=bool(
        CC.longActive and actuators.longControlState == LongCtrlState.pid and
        not CS.out.gasPressed and not CS.out.brakePressed))
    if self.low_speed_brake is not None:
      lcs = actuators.longControlState
      self.accel = self.low_speed_brake.update(target, self.accel, CS.out.aEgo, CS.out.vEgo,
        active=bool(CC.longActive and lcs in (LongCtrlState.pid, LongCtrlState.stopping) and
                    not CS.out.gasPressed and not CS.out.brakePressed),
        stopping=lcs == LongCtrlState.stopping)
      self.accel = float(np.clip(self.accel, self.params.BOSCH_ACCEL_MIN, ACCEL_MAX_TAKEOFF))
    pre_pid_accel = self.accel
    if self.brake_pid is not None:
      self.accel = self._update_brake_pid(CC, CS, self.accel)
    if self.low_speed_brake is None and actuators.longControlState == LongCtrlState.stopping:
      # MVL 87cbbd552: while stopping the request may fall at most 0.1 m/s^2 per s (Bosch-A: LowSpeedBrakeAssist has its own)
      self.accel = max(self.accel, self.last_applied_brake - BOSCH_STOPPING_DECEL_RATE * 2 * DT_CTRL)
    self.last_applied_brake = self.accel
    self.accel = float(np.clip(self.accel, self.params.BOSCH_ACCEL_MIN, ACCEL_MAX_TAKEOFF))
    self.pre_pid_accel = pre_pid_accel
    if self.launch_tune_enabled:
      self._update_launch_window(actuators.longControlState == LongCtrlState.stopping, CC.longActive,
                                 CS.out.gasPressed, CS.out.brakePressed, CS.out.vEgo)
    if self.launch_window is not None:
      if self.launch_tune_enabled:  # the Accord launch tune owns the launch: Smooth Launch is skipped, never stacked
        self.launch_window.reset()
        self.launch_open = False
      else:
        self.launch_open = self.launch_window.update(actuators.longControlState == LongCtrlState.stopping, bool(CC.longActive),
                                                     bool(CS.out.gasPressed or CS.out.brakePressed), CS.out.vEgo)
    if self.civic_learner is not None:
      return self._update_civic(CC, CS, hill_brake, wind_brake_mps2, min_gas)
    gas_pedal_force = self.accel + hill_brake
    if self.CP.carFingerprint not in HONDA_BOSCH_RADARLESS:
      gas_pedal_force += wind_brake_mps2 * self.bosch_wind_factor
      # When CrvGasLearner is active, it owns lag-aligned gas, wind, and alpha learning (never run the unlagged
      # sign-only legacy wind estimator, which drifts downward during city coasting).
      if (self.crv_learner is None and actuators.longControlState == LongCtrlState.pid and
          not CS.out.gasPressed and not self.launch_window_open and not self.launch_open):
        gas_error = self.accel - CS.out.aEgo
        if gas_error != 0.0 and gas_pedal_force > min_gas:
          if self.CP.carFingerprint == CAR.HONDA_INSIGHT:
            gas_learn_speed = 150.0
          elif self.CP.carFingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR):
            gas_learn_speed = 300.0
          else:
            gas_learn_speed = 50.0
          gas_learn_force = gas_pedal_force
          self.bosch_gas_factor = float(np.clip(self.bosch_gas_factor + gas_error / gas_learn_speed * gas_learn_force, 0.1, 3.0))
        if gas_error != 0.0 and (not CS.out.brakePressed) and (CS.out.vEgo > 0.0):
          wind_lo, wind_hi = self.wind_bounds if self.wind_bounds is not None else (0.1, 3.0)
          wind_adjust = 1.0 + wind_brake_mps2 / self.wind_learn_speed
          if gas_error > 0.0:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor * wind_adjust, wind_lo, wind_hi))
          else:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor / wind_adjust, wind_lo, wind_hi))
        if gas_pedal_force <= 0.0:
          self.bosch_wind_factor = max(self.bosch_wind_factor, self.bosch_wind_factor_before_brake)
        else:
          self.bosch_wind_factor_before_brake = self.bosch_wind_factor
        # gas saturation, not the accel clip: the gas lookup tops out at BOSCH_ACCEL_MAX, so the learners freeze there
        if gas_pedal_force >= self.params.BOSCH_ACCEL_MAX:
          self.bosch_gas_factor = min(self.bosch_gas_factor, self.bosch_gas_factor_before_gasmax)
          self.bosch_wind_factor = min(self.bosch_wind_factor, self.bosch_wind_factor_before_gasmax)
        else:
          self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
          self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor
    launch_factor = self.bosch_gas_factor
    if self.launch_window_open:
      launch_factor = BOSCH_A_LAUNCH_FACTOR
    elif self.launch_open and self.launch_learner is not None:
      launch_factor = self.launch_learner.gain
    elif (self.crv_learner is not None and self.accel > 0.1 and
          CS.out.vEgo < CRV_LAUNCH_GAS_V_MAX and self.bosch_gas_factor < CRV_LAUNCH_GAS_FACTOR_MIN):
      launch_factor = float(np.interp(CS.out.vEgo, [0.0, CRV_LAUNCH_GAS_V_MAX],
                                      [CRV_LAUNCH_GAS_FACTOR_MIN, self.bosch_gas_factor]))
    if self.crv_learner is not None:
      # Anchor CR-V 5G throttle scaling at min_gas (-0.2) so gas reaches 0 smoothly at the coast boundary
      # instead of stepping from ~70 units to off when gas_factor < 1.0.
      gas_lookup_input = (gas_pedal_force + self.gas_alpha - min_gas) * launch_factor + min_gas
    else:
      gas_lookup_input = (gas_pedal_force + self.gas_alpha) * launch_factor
    lookup_gas = float(np.interp(gas_lookup_input, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    rate_limited = min(lookup_gas, max(60.0, self.bosch_last_gas + 60.0))
    self.gas = rate_limited
    stopping = self.stopping_flag(actuators.longControlState)
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive)
    self._update_launch_learner(CS.out.aEgo, actuators.longControlState == LongCtrlState.stopping)
    if self.crv_learner is not None:
      self.gas = self._crv_launch_gas(CC, CS.out, now_nanos, lookup_gas, rate_limited)
      # Match hondacan's actual gas gate. A ramped or clipped gas command cannot identify the full lookup.
      car = CS.out
      eligible = (now_nanos is not None and self.pitch_valid and CC.longActive and actuators.longControlState == LongCtrlState.pid and
                  car.canValid and not car.canTimeout and not car.standstill and not car.gasPressed and not car.brakePressed and
                  not self.bosch_braking and min_gas < gas_pedal_force < self.params.BOSCH_ACCEL_MAX and
                  self.accel < self.params.BOSCH_ACCEL_MAX and self.gas == lookup_gas and
                  0.0 < self.gas < self.params.BOSCH_GAS_LOOKUP_V[-1])
      sample = Sample(now_nanos or 0, self.accel, gas_pedal_force, self.pitch, car.vEgo, wind_brake_mps2)
      self.bosch_gas_factor, self.bosch_wind_factor, self.gas_alpha = self.crv_learner.update(
        sample, car.aEgo, eligible=eligible, gas=self.bosch_gas_factor, wind=self.bosch_wind_factor,
        alpha=self.gas_alpha, min_force=min_gas)
    else:
      self._learn_gas_alpha(CC, CS, gas_pedal_force, min_gas)
      self.gas_alpha_store.maybe_save(self.gas_alpha)
    self.bosch_last_gas = self.gas
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

  def _crv_launch_gas(self, CC, car, now_ns, lookup, rate_limited):
    """Smooth the handoff from stop release to the ordinary gas rate limit."""
    edge = self.brake_edge
    previous_accel = self.crv_launch_accel
    self.crv_launch_accel = self.accel
    if (edge is None or edge.ramp_s != BOSCH_A_LAUNCH_GAS_RAMP_S or edge.release_s >= edge.ramp_s or
        self.bosch_braking or now_ns is None or not CC.longActive or CC.actuators.longControlState != LongCtrlState.pid or
        not self.pitch_valid or not car.canValid or car.canTimeout or car.gasPressed or car.brakePressed or
        self.accel <= 0.0 or self.accel < previous_accel - 0.05 or not math.isfinite(lookup)):
      self.crv_launch_ns = None
      return self.gas

    # Arm once, on an actual standstill release. An interruption cannot re-arm a partial ramp.
    if edge.release_s == 0.0:
      self.crv_launch_ns = now_ns if car.standstill else None
    if self.crv_launch_ns is None or abs((now_ns - self.crv_launch_ns) * 1e-9 - edge.release_s) > 2 * edge.dt:
      self.crv_launch_ns = None
      return self.gas
    if edge.release_s <= CRV_LAUNCH_SETTLE_S:
      return self.gas

    # Applying the ramp to an already rate-limited value compounds the delay on each frame.
    # Gradually target the ramp on the current lookup, still bounded by both original limits.
    weight = (edge.release_s - CRV_LAUNCH_SETTLE_S) / (edge.ramp_s - CRV_LAUNCH_SETTLE_S)
    return min(rate_limited, self.gas + weight * (edge.limit_gas(lookup) - self.gas))

  def stopping_flag(self, long_control_state) -> bool:
    """MVL 770d31735: stopping needs accel <= 0 as well, so a positive request is never held as a stop."""
    return long_control_state == LongCtrlState.stopping and self.accel <= 0.0

  def _update_brake_pid(self, CC, CS, accel: float) -> float:
    """MVL integral-only extra brake: active for accel < 1e-3 and vEgo < 3 except |vEgo| < 1e-3 (standstill); elsewhere
    released 0.02 per frame.
    The error uses the accel before the PID (34ff44694). Never adds gas. Also released when long control is not
    active or the driver is on the gas (the integrator must not wind while openpilot is not commanding)."""
    pid = self.brake_pid
    v_ego = CS.out.vEgo
    if CC.longActive and not CS.out.gasPressed and accel < 1e-3 and v_ego < BOSCH_BRAKE_PID_V_MAX and not (-1e-3 < v_ego < 1e-3):
      addon = pid.update(error=accel - CS.out.aEgo, speed=v_ego)
      return min(accel, accel + float(addon))
    if pid.i < 0.0:
      pid.i = min(0.0, pid.i + BOSCH_BRAKE_PID_RELEASE)
    else:
      pid.reset()
    return min(accel, accel + pid.i)

  def _learn_gas_alpha(self, CC, CS, gas_pedal_force: float, min_gas: float):
    """MVL gasalpha update: alpha += (accel_before_pid - aEgo) / learn_speed / 10, in a force window relative to the
    gas-on threshold, above 1 m/s, long control in pid and no driver gas. Also not while the driver brakes."""
    if self.gas_response is not None:
      return  # the Odyssey gas-response loop owns this error; the saved alpha stays applied but stops learning
    if not (CC.longActive and CC.actuators.longControlState == LongCtrlState.pid and not CS.out.gasPressed and
            not CS.out.brakePressed and CS.out.vEgo > GAS_ALPHA_MIN_SPEED):
      return
    if not (min_gas + GAS_ALPHA_WINDOW_LO < gas_pedal_force < min_gas + GAS_ALPHA_WINDOW_HI):
      return
    fp = self.CP.carFingerprint
    if fp in (CAR.HONDA_INSIGHT, CAR.HONDA_CIVIC_BOSCH):
      learn_speed = 150.0
    elif fp in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR):
      learn_speed = 300.0
    else:
      learn_speed = 50.0
    gas_error = self.pre_pid_accel - CS.out.aEgo
    if math.isfinite(gas_error):
      self.gas_alpha = float(np.clip(self.gas_alpha + gas_error / learn_speed / 10.0, ALPHA_MIN, ALPHA_MAX))

  def _update_civic(self, CC, CS, hill_brake, wind_brake_mps2, min_gas):
    actuators = CC.actuators
    learner = self.civic_learner
    gas_pedal_force = self.accel + hill_brake + wind_brake_mps2 * learner.windfactor
    at_accel_max = gas_pedal_force >= self.params.BOSCH_ACCEL_MAX
    if not at_accel_max and learner.calib.guard_lookup_saturation:
      # applied factor from before this tick's update: the factor may not rise while the gas table is already saturated
      at_accel_max = gas_lookup_accel(gas_pedal_force, hill_brake, learner.gasfactor, min_gas,
                                      learner.calib) >= self.params.BOSCH_GAS_LOOKUP_BP[-1]
    learner.update(self.accel, CS.out.aEgo, gas_pedal_force, wind_brake_mps2,
                   engaged=CC.longActive and actuators.longControlState == LongCtrlState.pid and not self.launch_open,
                   gas_pressed=CS.out.gasPressed, brake_pressed=CS.out.brakePressed, v_ego=CS.out.vEgo,
                   pitch=self.pitch, at_accel_max=at_accel_max)
    # Saved values are the learned factors; the applied ones trail them through the filter.
    self.bosch_gas_factor = learner.raw_gasfactor
    self.bosch_wind_factor = learner.raw_windfactor
    gain = self.launch_learner.gain if self.launch_open and self.launch_learner is not None else learner.gasfactor
    lookup = gas_lookup_accel(gas_pedal_force + self.gas_alpha, hill_brake, gain, min_gas, learner.calib)
    self.gas = float(np.interp(lookup, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    self._learn_gas_alpha(CC, CS, gas_pedal_force, min_gas)
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    stopping = self.stopping_flag(actuators.longControlState)
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive)
    self._update_launch_learner(CS.out.aEgo, actuators.longControlState == LongCtrlState.stopping)
    self.bosch_last_gas = self.gas  # the base gas; the response trim below is not fed back into the ramp limit
    if self.gas_response is not None:
      self.gas = odyssey_gas_response.apply_gas_response(
        self.gas_response, self.gas, self.accel, CS.out.aEgo, CC.longActive, self.bosch_braking, CS.out.gasPressed,
        self.params.BOSCH_GAS_LOOKUP_V[-1])
    self.gas_alpha_store.maybe_save(self.gas_alpha)
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

  def _update_braking(self, gas_pedal_force, stopping, long_active):
    """Brake request; on Bosch-A harness cars also the minimum hold and the gas ramp after release (self.gas)."""
    if self.brake_edge is None:
      return update_honda_bosch_braking(self.bosch_braking, gas_pedal_force, stopping, long_active)
    braking = self.brake_edge.update(gas_pedal_force, stopping, long_active)
    self.gas = self.brake_edge.limit_gas(self.gas)
    return braking

  def _update_launch_learner(self, a_ego, stopping):
    """After the ramp step, so it sees this tick's brake_edge.limited; no output depends on it. Idle while the Accord tune owns the launch."""
    if self.launch_window is None or self.launch_learner is None or self.brake_edge is None or self.launch_tune_enabled:
      return
    self.launch_learner.update(self.launch_window, self.accel, a_ego, stopping, self.brake_edge.limited)
