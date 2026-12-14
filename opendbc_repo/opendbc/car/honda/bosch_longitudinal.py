import math

import numpy as np

from opendbc.car import ACCEL_MAX_TAKEOFF, ACCELERATION_DUE_TO_GRAVITY, DT_CTRL, structs
from opendbc.car.honda.bosch_a_radar import VERIFIED_BOSCH_A_CARS
from opendbc.car.common.pid import PIDController
from opendbc.car.honda.bosch_gas_alpha import ALPHA_MAX, ALPHA_MIN, GasAlphaStore
from opendbc.car.honda.brake_onset import BrakeOnsetCompensation
from opendbc.car.honda.bosch_low_speed_brake import LowSpeedBrakeAssist
from opendbc.car.honda.bosch_coast_learner import CivicCoastLearner, clamp_decel, coast_prior
from opendbc.car.honda.bosch_launch import LaunchGainLearner, LaunchWindow
from opendbc.car.honda.bosch_gas_learner import CIVIC_CALIB, CRV_CALIB, CivicGasLearner, LEARN_VERSION, gas_lookup_accel
from opendbc.car.honda.values import CAR, HondaFlags

LongCtrlState = structs.CarControl.Actuators.LongControlState
# Cars on the ns live gas learner, each with its own calibration; every other car keeps the shared learner.
GAS_LEARNER_CALIB = {CAR.HONDA_CIVIC_BOSCH: CIVIC_CALIB, CAR.HONDA_CRV_5G: CRV_CALIB}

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
#     The Civic launch-gain learner (bosch_launch.py) skips any launch in which a release ramp capped the gas on a measured tick
#     (BoschABrakeEdge.limited); the ramp and every output are unchanged. Static and replay evidence only.
# Stopping still forces the request on, and a long-control drop still clears it, exactly as before.
# Runs on every car with the Bosch-A radar harness (bosch_a_harness), owner 2026-10-24: the CR-V 5G is static only.
BOSCH_A_BRAKE_FORCE_ON = -0.20
BOSCH_A_BRAKE_MIN_HOLD_S = 1.5
BOSCH_A_BRAKE_HOLD_ESCAPE = 0.2
BOSCH_A_RELEASE_GAS_START = 35.0
BOSCH_A_RELEASE_GAS_RAMP_S = 1.0
BOSCH_A_LAUNCH_GAS_RAMP_S = 0.5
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

# Near-standstill brake hold. Route f4 seg1 (2026-11-18), stop at mono ~48729.5 s: vEgo fell below 0.3 m/s, LowSpeedBrakeAssist
# (V_RESET 0.3) dropped its extra brake and the command went -0.52 -> -0.36. The road was uphill (pitch 0.037 rad), so
# hill_brake was ~+0.37 and gas_pedal_force = accel + hill_brake + wind was ~0.0, above BOSCH_BRAKE_FORCE_RELEASE. The 1.5 s
# minimum hold had expired, so the edge released: ACC_CONTROL sent BRAKE_REQUEST=0 with gas 35-38 for 4 frames, the car let go
# of its brakes for ~130 ms and re-applied them when longControlState went to stopping (a felt jolt). It repeated at +3.35 s,
# and two other flaps had only 0.01-0.02 of margin. Static reasoning from that log; no closed-loop evidence.
#   BOSCH_A_NEAR_STOP_HOLD_V: below this speed an existing brake request is kept while the commanded accel (before
#     hill/wind compensation) is not asking to move.
#   BOSCH_A_NEAR_STOP_GO_ACCEL: a commanded accel above this (launch, or the planner asking to creep) releases exactly as before.
# The hold never starts a brake request from not-braking.
BOSCH_A_NEAR_STOP_HOLD_V = 1.0
BOSCH_A_NEAR_STOP_GO_ACCEL = 0.0

# Coast Before Braking (HondaBoschCoast, default off; replayed only, never road-tested). Level-road deceleration of the 2019
# Civic with no gas and no brake: 32 zero-pedal stretches, 56 s, fit docs/replays/2026-12-09-coast-replay.md section 2
# (95% CI on c0 is 0.12 to 0.29, so this is a first estimate). The wind term is added on both sides of the compare, so it
# cancels against the learner-scaled wind term inside the pedal force.
BOSCH_A_COAST_BP = [8.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0]  # m/s
BOSCH_A_COAST_DECEL = [0.214, 0.218, 0.225, 0.233, 0.242, 0.254, 0.268]  # m/s^2, positive = slowing
BOSCH_A_COAST_MIN_V = 8.0  # below it the brake edge and the gas are untouched
BOSCH_A_COAST_BRAKE_MARGIN = 0.15  # brake on below coast_force - this (never above BOSCH_A_BRAKE_FORCE_ON)
BOSCH_A_COAST_RELEASE_MARGIN = 0.03  # brake release above coast_force - this (never above BOSCH_BRAKE_FORCE_RELEASE)
# Coast never holds off the brake past this REQUEST (planner accel, flat road), whatever the learned fit or wind convention says
# (2026-12-14 audit; ATM ports measured -0.68 without it). Static: our worst case is -0.538. It is a request-space floor: the
# edge compares the pedal force (accel + hill + wind + flat-coast shift), so the floor is moved into force by the non-request
# terms (force_offset, plus the hill term when uphill) and capped at BOSCH_A_BRAKE_FORCE_ON, so coast never brakes earlier than
# the no-coast thresholds do.
BOSCH_A_COAST_BRAKE_ON_FLOOR = -0.50
BOSCH_A_COAST_RESUME_MARGIN = 0.10  # once coasting, gas resumes only when the force exceeds coast_force + this (replay D_M10)
# Coast dwell. Without it coast ended the first tick the force passed coast_force + RESUME_MARGIN, so planner noise of a few hundredths
# bounced gas -> coast -> gas. Evidence (2026-12-13 routes 163/165/166/167, open-loop replay of the real BoschLongitudinal with the
# learner bins seeded as on the car, 99.6 min engaged above 8 m/s; docs/replays/2026-12-13-coast-dwell-replay.md): the coast->gas
# exits all sit at force - coast_force = 0.11, i.e. at the 0.10 margin. Baseline 245 coast episodes (32 under 0.3 s), 51.2/h
# gas-coast-gas within 3 s, 5.31 transitions/min. Dwell sweep at override 0.30: 0.8 s 26.5/h, 1.2 s 23.5/h, 1.5 s 19.3/h,
# 1.6 s 6.6/h gas-coast-gas (episodes 190/186/161/161); 1.5 s is the top of the 1.0-1.5 s range asked for. The 3 s metric is noisy
# between 1.5 and 1.6 s, so the choice is the range limit, not a fitted optimum. Largest force-over-coast held in the replay
# was 0.297, so no tick was held that the 0.30 override would have released. REPLAY ONLY, no road evidence.
# For DWELL_S after coast starts the gas resumes only past coast_force + DWELL_OVERRIDE_MARGIN; after that the 0.10 margin above
# applies. Brake is not touched: braking ends coast on the same tick, and the brake edge thresholds are unchanged.
# Entry (2026-12-14): coast engages only when the gas request is at or below coast_force + ENTRY_MARGIN (the margin is the
# whole fix; a time delay was tried in replay and removed: it cut the coast share and raised the gas-coast-gas flicker). The
# plausibility of the learned fit is decided once per drive (CivicCoastLearner.freeze_plausible), so it cannot flip mid-drive.
BOSCH_A_COAST_ENTRY_MARGIN = 0.05        # m/s^2
BOSCH_A_COAST_DWELL_S = 1.5             # s
BOSCH_A_COAST_DWELL_OVERRIDE_MARGIN = 0.30  # m/s^2; a request this far above the coast force is real demand, not noise
# Brake soft start (coast band on only). A brake request that turns on straight out of a coast ramps the commanded accel
# from the coast force (converted to accel terms) to the request over SOFT_START_S, so the car does not step from a zero-pedal
# coast into a full request. It never brakes harder than the request and never softer than the coast force, ends at the request
# after SOFT_START_S, and is skipped for a request at or below SOFT_START_SKIP and while stopping. The brake edge is untouched.
# Values: Edward, EdwardApollo/openpilot-ptm-private 707bbcecae (ramp, skip) and fccd5862e0 (ramp starts from the coast force in
# accel terms), Accord. NOT yet validated on the Civic: static tests only.
BOSCH_A_COAST_SOFT_START_S = 0.5      # s; Edward 707bbcecae, Accord; not yet validated on the Civic
BOSCH_A_COAST_SOFT_START_SKIP = -1.0  # m/s^2; Edward 707bbcecae, Accord; not yet validated on the Civic (a request at or below it is sent in full)
# Coast guard (coast band on only). While the coast holds the gas closed over a gas the lookup would give (coast_withhold), a
# measured accel (aEgo, low-passed) that stays GUARD_DEFICIT below the commanded accel for GUARD_S hands the gas back to the
# lookup (coast_in and coast_withhold cleared), and the coast may not hold the gas closed again until the commanded accel has
# dropped GUARD_CLEAR below its value at the trip or GUARD_HOLD_S has passed. A brake request, a long-control drop, a pedal, a
# stop or leaving the coast speed range clear it too. The brake request is decided before the guard and never sees it.
# Values: Edward, EdwardApollo/openpilot-ptm-private dba1efd593, Accord (his replay: 13 drives, trips on 3 of 4 stretches that
# lost >= 0.25 m/s^2 against the request and on none of 35 others). NOT yet validated on the Civic: static tests only.
BOSCH_A_COAST_GUARD_DEFICIT = 0.25   # m/s^2; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_S = 0.7          # s; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_TAU = 0.3        # s, low-pass on aEgo for the deficit; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_CLEAR = 0.25     # m/s^2; Edward dba1efd593, Accord; not yet validated on the Civic
BOSCH_A_COAST_GUARD_HOLD_S = 10.0    # s; Edward dba1efd593, Accord; not yet validated on the Civic

# ECON eco profile (Civic Bosch only; the ECON button is the switch, CarState.econ_on). With ECON off nothing below runs and
# every output is bit-identical to the code before it (tests/test_bosch_econ_profile.py). With ECON on, only the POSITIVE accel
# request is shaped, before the gas lookup and the gas learner, so the learner and the CAN accel both see the command actually sent.
# Braking, stopping, the brake edge, the hill/brake term and every request at or below zero are never touched.
# Evidence for every number here: chosen, not fitted. Replay of routes 163/165 showed no gas-gain difference between ECON on and
# off (k_ON/k_OFF 0.97, CI 0.88-1.07, 15-25 m/s) and about -240 RPM with ECON on at gas 400-600 (the CVT revs with how hard and
# how fast the gas rises). Tune from Peter's ECON A/B drive.
#   ECON_ACCEL_SCALE: positive planner accel is multiplied by this above ECON_SCALE_MIN_V (blended in over the next
#     ECON_SCALE_V_BLEND m/s so there is no step at the speed edge).
#   ECON_SCALE_LO / _HI: a request at or below LO is never scaled (it is what keeps a lead gap); the scale blends in linearly
#     up to HI, so the scaled output is continuous in the request.
#   ECON_ACCEL_RISE: a positive request may rise at most this fast. Falling requests are never limited. The only upward limit already
#     in the path is the gas step cap (+60 gas units per 50 Hz tick, about 4 m/s^3 on the lookup slope), looser than this, so this one binds.
#     It is not applied while the launch window is open (the launch scale below is the launch's softening).
#   ECON_LAUNCH_SCALE: while the Smooth Launch window is open the positive accel is multiplied by this instead (no speed or
#     request gate), eased in and out over ECON_BLEND_S. It is applied to the command before the gas lookup; the launch gain
#     learner is not changed, and it is not allowed to learn from a launch with the profile active (see _update_civic).
#   ECON_BLEND_S: an ECON switch (and the launch scale edge) eases in or out over this long, so no tick steps the command.
ECON_ACCEL_SCALE = 0.85
ECON_SCALE_MIN_V = 5.0       # m/s
ECON_SCALE_V_BLEND = 1.0     # m/s
ECON_SCALE_LO = 0.3          # m/s^2
ECON_SCALE_HI = 0.6          # m/s^2
ECON_ACCEL_RISE = 0.8        # m/s^3
ECON_LAUNCH_SCALE = 0.85
ECON_BLEND_S = 1.0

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

  def update(self, gas_pedal_force: float, stopping: bool, long_active: bool,
             v_ego: float = math.inf, accel: float = 0.0, coast_force: float | None = None,
             force_offset: float = 0.0, hill_brake: float = 0.0) -> bool:
    """coast_force None = the thresholds as they always were (force_offset and hill_brake are ignored). Given, the on and release
    thresholds move down to it. force_offset = the non-request, non-hill terms in gas_pedal_force (wind, flat-coast shift) and
    hill_brake = the hill term, both exactly as added, so the floor is in request (planner accel) space."""
    brake_on = BOSCH_A_BRAKE_FORCE_ON
    brake_release = BOSCH_BRAKE_FORCE_RELEASE
    if coast_force is not None:
      floor_force = min(BOSCH_A_COAST_BRAKE_ON_FLOOR + force_offset + max(hill_brake, 0.0), BOSCH_A_BRAKE_FORCE_ON)
      brake_on = max(min(brake_on, coast_force - BOSCH_A_COAST_BRAKE_MARGIN), floor_force)
      brake_release = min(max(min(brake_release, coast_force - BOSCH_A_COAST_RELEASE_MARGIN),
                              brake_on + BOSCH_A_COAST_BRAKE_MARGIN - BOSCH_A_COAST_RELEASE_MARGIN), BOSCH_BRAKE_FORCE_RELEASE)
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
      near_stop_hold = v_ego < BOSCH_A_NEAR_STOP_HOLD_V and accel <= BOSCH_A_NEAR_STOP_GO_ACCEL
      self.braking = near_stop_hold or held or gas_pedal_force <= brake_release
    else:
      self.braking = gas_pedal_force < brake_on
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
    if self.braking or self.release_s >= self.ramp_s or gas <= BOSCH_A_RELEASE_GAS_START:
      return gas
    self.limited = True
    return BOSCH_A_RELEASE_GAS_START + (gas - BOSCH_A_RELEASE_GAS_START) * self.release_s / self.ramp_s


# Civic gas cap with ECON off (2026-12-13, replay only: route 167, ECON off, gas sat at the 1200 cap on 137 ticks and on 4 of 5
# launches; ECON on, 1 tick). The panda allows 2000 (honda.h HONDA_BOSCH_LONG_LIMITS.max_gas). The table keeps its 1200 top at
# lookup 2.0, so the request-to-gas line below 1200 is unchanged; above 2.0 the same slope continues until the cap. The cap is
# 1600 only while ECON_STATUS is fresh and reads off; ECON on, stale or never seen it is 1200. It moves between the two at
# 400 per second so an ECON change never steps the gas. Not driven yet.
BOSCH_GAS_CAP_ECON_OFF = {CAR.HONDA_CIVIC_BOSCH: 1600.0}
BOSCH_GAS_CAP_RAMP_S = 1.0
# Speed gate (owner approved 2026-12-13): the 1600 cap needs vEgo > ON and drops back at vEgo < OFF (hysteresis band 3.5-4.5 m/s,
# about 8-10 mph), so stop-and-go and launches stay at 1200. Evidence, replay only (open loop, route 167 12-13 evening): 129 ticks
# above 1200, all at vEgo < 1.64 m/s, 89 of them with a lead under 15 m. Not driven.
BOSCH_GAS_CAP_MIN_V_ON = 4.5
BOSCH_GAS_CAP_MIN_V_OFF = 3.5


CIVIC_FLAT_COAST_WIND_V = 8.0  # m/s; Civic wind term is zero from here up
CIVIC_FLAT_COAST_SHIFT = 0.037  # m/s^2 added to the Civic pedal force so flat-road coast is about -0.25


def get_honda_bosch_wind_brake_mps2(v_ego: float) -> float:
  return float(np.interp(v_ego, [0.0, 13.4, 22.4, 31.3, 40.2], [0.0, 0.049, 0.136, 0.267, 0.441]))

def get_honda_bosch_coast_force(v_ego: float, wind_factor: float, decel: float | None = None) -> float:
  """Pedal force at which a closed throttle already gives the requested decel: -decel + wind(v) * wind_factor.
  decel is the total zero-pedal decel at v_ego; None is the fixed table, clamped like the learned one."""
  if decel is None:
    decel = clamp_decel(float(np.interp(v_ego, BOSCH_A_COAST_BP, BOSCH_A_COAST_DECEL)))
  return -decel + get_honda_bosch_wind_brake_mps2(v_ego) * wind_factor

def bosch_a_harness(cp):
  """A verified classic Bosch car running the Bosch-A radar harness (same car gate as BoschARadar)."""
  return (cp.carFingerprint in VERIFIED_BOSCH_A_CARS and not cp.radarUnavailable and
          not cp.flags & (HondaFlags.BOSCH_RADARLESS | HondaFlags.BOSCH_CANFD | HondaFlags.BOSCH_ALT_RADAR))

def qualified(cp):
  return (cp.brand == "honda" and cp.carFingerprint in CLASSIC_BOSCH_CARS and cp.flags & HondaFlags.BOSCH and
          not cp.flags & HondaFlags.BOSCH_CANFD and cp.openpilotLongitudinalControl and
          not cp.passive and not cp.dashcamOnly and not cp.notCar and
          bool(cp.flags & HondaFlags.BOSCH_RADARLESS) == (cp.carFingerprint in HONDA_BOSCH_RADARLESS))


class EconAccelShaper:
  """ECON eco profile on the positive accel request (constants and evidence above). One update() per control tick (50 Hz)."""
  def __init__(self, dt: float):
    self.dt = dt
    self.reset()

  def reset(self):
    self.w = 0.0     # 0 = ECON off, 1 = fully on; eases over ECON_BLEND_S
    self.lb = 0.0    # launch-scale weight, eases the same way
    self.prev = 0.0  # the fully shaped (w = 1) request of the last tick; tracks the raw request while the profile is off

  def update(self, raw: float, econ_on: bool, v_ego: float, launch_open: bool, shape: bool) -> float:
    step = self.dt / ECON_BLEND_S
    self.w = min(1.0, self.w + step) if econ_on else max(0.0, self.w - step)
    self.lb = min(1.0, self.lb + step) if launch_open else max(0.0, self.lb - step)
    if (self.w == 0.0 and not econ_on) or not shape or not math.isfinite(raw):
      self.prev = raw
      return raw
    scale = 1.0 - (1.0 - ECON_ACCEL_SCALE) * min(1.0, max(0.0, (v_ego - ECON_SCALE_MIN_V) / ECON_SCALE_V_BLEND)) * \
            min(1.0, max(0.0, (raw - ECON_SCALE_LO) / (ECON_SCALE_HI - ECON_SCALE_LO)))
    scale = min(scale, 1.0 - (1.0 - ECON_LAUNCH_SCALE) * self.lb)
    shaped = raw * scale if raw > 0.0 else raw
    if shaped > 0.0 and not launch_open:
      # from a request at or below zero the first positive value starts at zero and climbs, so nothing negative is touched
      shaped = min(shaped, max(self.prev + ECON_ACCEL_RISE * self.dt, 0.0))
    self.prev = shaped
    return shaped if self.w >= 1.0 else raw + self.w * (shaped - raw)


class BoschLongitudinal:
  def __init__(self, cp, params, launch_tune=None):
    if not qualified(cp):
      raise ValueError("Honda road load requires its admitted classic Bosch profile")
    self.CP = cp
    self.params = params
    self.pitch = 0.0
    self.accel = 0.0
    self.gas = 0.0
    self.bosch_braking = False
    self.bosch_last_gas = 0.0
    # Civic Bosch runs the ns live gas learner (bosch_gas_learner.py); every other car keeps the shared learner below.
    calib = GAS_LEARNER_CALIB.get(cp.carFingerprint)
    self.civic_learner = CivicGasLearner(calib=calib) if calib is not None else None
    self.gas_cap_hi = BOSCH_GAS_CAP_ECON_OFF.get(cp.carFingerprint, float(params.BOSCH_GAS_LOOKUP_V[-1]))
    self.gas_cap_fast = False  # speed-gate hysteresis state
    self.gas_cap = float(params.BOSCH_GAS_LOOKUP_V[-1])  # starts at the table top (1200); only a fresh ECON-off reading raises it
    self.learner_version = LEARN_VERSION if self.civic_learner is not None else None
    self.learner_start_gas = calib.start_gasfactor if calib is not None else 1.0
    # Bosch-A harness cars only (owner 2026-10-24). The brake_onset.py fit and the edge numbers are from the Civic;
    # on the CR-V 5G they are static only. update() runs every other control frame.
    bosch_a = bosch_a_harness(cp)
    self.brake_onset = BrakeOnsetCompensation(2 * DT_CTRL) if bosch_a else None
    self.brake_edge = BoschABrakeEdge(2 * DT_CTRL) if bosch_a else None
    self.low_speed_brake = LowSpeedBrakeAssist(2 * DT_CTRL) if bosch_a else None
    # Coast Before Braking (HondaBoschCoast). Off unless set_coast(True); bosch_a cars only (the brake edge is theirs).
    self.coast_enabled = False
    self.coast_in = False       # gas -> coast hysteresis state: True from the first tick the gas is off until the force clears the band
    self.coast_dwell_s = 0.0     # s since the current coast began (see BOSCH_A_COAST_DWELL_S)
    self.coast_withhold = False  # this tick the gas is held at zero inside the band although the request alone would give gas
    self.coast_active = False    # last tick: no brake request, coast band active, and coasting (see _update_braking); the soft start reads it
    self.soft_start_s = 0.0      # s into the brake soft-start ramp; 0.0 = not ramping
    self.soft_start_from = 0.0   # the coast force in accel terms when the ramp began
    self.coast_a_ego = None      # low-passed aEgo for the coast guard; None until the first sample with the toggle on
    self.coast_guard_s = 0.0     # s the measured accel has been GUARD_DEFICIT below the command with the gas withheld
    self.coast_guard_hold_s = 0.0  # s left of the block after a guard hand-back; 0.0 = not blocked
    self.coast_guard_accel = 0.0   # the commanded accel when the guard tripped
    # Learns the zero-pedal decel behind the table (bosch_coast_learner.py). Only ever updated or persisted with the toggle on.
    self.coast_learner = CivicCoastLearner(2 * DT_CTRL, coast_prior(cp.carFingerprint)) if bosch_a else None
    # Smooth Launch: always on, Civic Bosch-A only (the gas learner it freezes is the Civic's); every other car has launch_window None.
    self.launch_window = LaunchWindow(2 * DT_CTRL) if bosch_a and cp.carFingerprint == CAR.HONDA_CIVIC_BOSCH else None
    self.launch_open = False
    self.launch_learner = LaunchGainLearner() if self.launch_window is not None else None
    self.econ_shaper = EconAccelShaper(2 * DT_CTRL) if cp.carFingerprint == CAR.HONDA_CIVIC_BOSCH else None
    self.pitch_valid = False
    # Launch tune: freeze the learner through a launch and boost the launch gas. Off until set_launch_tune
    # applies the saved preference (the launch_tune argument is a test override).
    self.launch_tune_enabled = bool(bosch_a and cp.carFingerprint == CAR.HONDA_ACCORD and launch_tune is True)
    self.launch_window_open = False
    self.launch_window_s = 0.0
    self.launch_move_s = None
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

  def set_coast(self, enabled: bool):
    self.coast_enabled = bool(enabled and self.brake_edge is not None)
    if self.coast_enabled and self.coast_learner is not None:
      self.coast_learner.freeze_plausible()  # decided here, held for the drive
    if not self.coast_enabled:
      self.coast_in = self.coast_withhold = False
      self.coast_dwell_s = 0.0
      self.coast_active = False
      self.soft_start_s = self.soft_start_from = 0.0
      self.coast_a_ego = None
      self.coast_guard_s = self.coast_guard_hold_s = self.coast_guard_accel = 0.0

  def set_factors(self, gas, wind, gas_econ=None):
    self.bosch_gas_factor_econ = None  # saved ECON-on gas factor; only the Civic learner has the slot
    if self.civic_learner is not None:
      self.civic_learner.load(gas, wind, gas_econ)
      self.bosch_gas_factor = self.civic_learner.raw_gasfactor
      self.bosch_gas_factor_econ = self.civic_learner.econ_gasfactor
      self.bosch_wind_factor = self.civic_learner.raw_windfactor
      return
    self.bosch_gas_factor = float(gas) if math.isfinite(gas) and 0.01 <= gas <= 3.0 else 1.0
    self.bosch_wind_factor = float(wind) if math.isfinite(wind) and 0.1 <= wind <= 5.0 else 1.0
    self.bosch_wind_factor_before_brake = self.bosch_wind_factor
    self.bosch_gas_factor_before_gasmax = self.bosch_gas_factor
    self.bosch_wind_factor_before_gasmax = self.bosch_wind_factor

  def observe_orientation(self, orientation):
    if len(orientation) == 3 and math.isfinite(orientation[1]):
      self.pitch = orientation[1]
      self.pitch_valid = True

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

  def update(self, CC, CS, accel):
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
    if self.coast_enabled:
      a_ego = float(CS.out.aEgo)
      dt = self.brake_edge.dt
      self.coast_a_ego = a_ego if self.coast_a_ego is None else (
        self.coast_a_ego + (a_ego - self.coast_a_ego) * dt / (BOSCH_A_COAST_GUARD_TAU + dt))
    if self.civic_learner is not None:
      return self._update_civic(CC, CS, hill_brake, wind_brake_mps2, min_gas)
    gas_pedal_force = self.accel + hill_brake
    force_offset = 0.0
    if self.CP.carFingerprint not in HONDA_BOSCH_RADARLESS:
      force_offset = wind_brake_mps2 * self.bosch_wind_factor
      gas_pedal_force += force_offset
      if actuators.longControlState == LongCtrlState.pid and (not CS.out.gasPressed) and not self.coast_in and not self.launch_window_open:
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
          wind_learn_speed = 100.0 if self.CP.carFingerprint in (CAR.ACURA_RDX_3G, CAR.ACURA_RDX_3G_MMR) else 1000.0
          wind_adjust = 1.0 + wind_brake_mps2 / wind_learn_speed
          if gas_error > 0.0:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor * wind_adjust, 0.1, 3.0))
          else:
            self.bosch_wind_factor = float(np.clip(self.bosch_wind_factor / wind_adjust, 0.1, 3.0))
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
    gas_lookup_input = (gas_pedal_force + self.gas_alpha) * launch_factor
    self.gas = float(np.interp(gas_lookup_input, self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V))
    self._learn_gas_alpha(CC, CS, gas_pedal_force, min_gas)
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    stopping = self.stopping_flag(actuators.longControlState)
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive, CS.out.vEgo,
                                              bool(CS.out.gasPressed or CS.out.brakePressed), force_offset, hill_brake)
    if self.coast_enabled:
      self._update_coast_learner(CC, CS, gas_pedal_force)
    self.bosch_last_gas = self.gas
    self.gas_alpha_store.maybe_save(self.gas_alpha)
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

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
    learner.set_econ(bool(getattr(CS, "econ_on", False)))  # missing attribute (other CarState) = ECON off; no-op when unchanged
    # Flat zero-gas coast (2026-12-11, replay only over 11 Civic routes): at closed throttle the car coasts at about
    # -0.25 m/s^2 at every speed, but the wind table assumed more drag with speed (-0.45 at 20 m/s). That gap kept
    # gas_error negative in mild decel and pulled the gas factor to its 0.6 floor on some routes. Drop the wind term
    # from 8 m/s up and shift the zero-gas point so flat coast is about -0.25. The learner sees the wind term used.
    # Civic only: the CR-V 5G shares this learner path but this fit is the Civic's.
    flat_coast = self.CP.carFingerprint == CAR.HONDA_CIVIC_BOSCH
    if flat_coast and CS.out.vEgo >= CIVIC_FLAT_COAST_WIND_V:
      wind_brake_mps2 = 0.0
    if self.launch_window is not None:
      self.launch_open = self.launch_window.update(actuators.longControlState == LongCtrlState.stopping, bool(CC.longActive),
                                                   bool(CS.out.gasPressed or CS.out.brakePressed), CS.out.vEgo)
    eco_active = False
    if self.econ_shaper is not None:
      # ECON eco profile: shape the positive request before the force, the learner and the lookup see it, so all three work on the
      # command actually sent. No-op (same float back) with ECON off; never runs in the stopping state or without long control.
      raw_accel = self.accel
      self.accel = self.econ_shaper.update(raw_accel, bool(getattr(CS, "econ_on", False)), CS.out.vEgo, self.launch_open,
                                           bool(CC.longActive and actuators.longControlState != LongCtrlState.stopping))
      if self.accel != raw_accel:
        self.pre_pid_accel += self.accel - raw_accel  # the gas-alpha learner compares against the command sent too
      eco_active = self.econ_shaper.w > 0.0  # the launch gain learner skips any measured tick with the profile on or easing out
    force_offset = wind_brake_mps2 * learner.windfactor
    gas_pedal_force = self.accel + hill_brake + force_offset
    if flat_coast:
      gas_pedal_force += CIVIC_FLAT_COAST_SHIFT  # same float order as before: the force is bit-identical
      force_offset += CIVIC_FLAT_COAST_SHIFT
    at_accel_max = gas_pedal_force >= self.params.BOSCH_ACCEL_MAX
    if not at_accel_max and learner.calib.guard_lookup_saturation:
      # applied factor from before this tick's update: the factor may not rise while the gas table is already saturated
      at_accel_max = gas_lookup_accel(gas_pedal_force, hill_brake, learner.gasfactor, min_gas,
                                      learner.calib) >= self.params.BOSCH_GAS_LOOKUP_BP[-1]
    learner.update(self.accel, CS.out.aEgo, gas_pedal_force, wind_brake_mps2,
                   engaged=CC.longActive and actuators.longControlState == LongCtrlState.pid and not self.coast_in and not self.launch_open,
                   gas_pressed=CS.out.gasPressed, brake_pressed=CS.out.brakePressed, v_ego=CS.out.vEgo,
                   pitch=self.pitch, at_accel_max=at_accel_max)
    # Saved values are the learned factors; the applied ones trail them through the filter.
    self.bosch_gas_factor = learner.off_gasfactor  # saved value = the ECON-off slot, whichever slot is active
    self.bosch_gas_factor_econ = learner.econ_gasfactor  # saved separately; None until the ECON-on slot is learned or loaded
    self.bosch_wind_factor = learner.raw_windfactor
    gas_lookup_force = gas_pedal_force + self.gas_alpha
    lookup = gas_lookup_accel(gas_lookup_force, hill_brake, self.launch_learner.gain if self.launch_open else learner.gasfactor,
                              min_gas, learner.calib)
    self.gas = self._civic_gas(lookup, CS)
    self._learn_gas_alpha(CC, CS, gas_pedal_force, min_gas)
    self.gas = min(self.gas, max(60.0, self.bosch_last_gas + 60.0))
    stopping = self.stopping_flag(actuators.longControlState)
    self.bosch_braking = self._update_braking(gas_pedal_force, stopping, CC.longActive, CS.out.vEgo,
                                              bool(CS.out.gasPressed or CS.out.brakePressed), force_offset, hill_brake)
    if self.launch_window is not None:  # after the ramp step, so it sees this tick's brake_edge.limited; no output depends on it
      self.launch_learner.update(self.launch_window, self.accel, CS.out.aEgo, actuators.longControlState == LongCtrlState.stopping,
                                 self.brake_edge.limited or eco_active)
    if self.coast_enabled:
      self._update_coast_learner(CC, CS, gas_pedal_force)
    self.bosch_last_gas = self.gas
    self.gas_alpha_store.maybe_save(self.gas_alpha)
    return self.accel, self.gas, gas_pedal_force, self.bosch_braking

  def _civic_gas(self, lookup: float, CS) -> float:
    """Gas for a table input. Up to the table top (lookup <= BP[-1]) it is exactly the 2-point table; above it the same slope
    continues until gas_cap, which eases between the table top and gas_cap_hi (400/s) with ECON fresh and off."""
    bp, v = self.params.BOSCH_GAS_LOOKUP_BP, self.params.BOSCH_GAS_LOOKUP_V
    base = float(v[-1])
    gas = float(np.interp(lookup, bp, v))
    econ_off_known = bool(getattr(CS, "econ_fresh", False)) and not bool(getattr(CS, "econ_on", False))
    v_ego = float(CS.out.vEgo)
    if v_ego > BOSCH_GAS_CAP_MIN_V_ON:
      self.gas_cap_fast = True
    elif v_ego < BOSCH_GAS_CAP_MIN_V_OFF:
      self.gas_cap_fast = False
    target = self.gas_cap_hi if (econ_off_known and self.gas_cap_fast) else base
    step = (self.gas_cap_hi - base) * 2 * DT_CTRL / BOSCH_GAS_CAP_RAMP_S  # update() runs every other control frame
    self.gas_cap = min(self.gas_cap + step, target) if target > self.gas_cap else target  # ramp up only; drops to the target at once
    if lookup > bp[-1] and self.gas_cap > base:
      slope = (v[-1] - v[0]) / (bp[-1] - bp[0])
      gas = min(base + slope * (lookup - bp[-1]), self.gas_cap)
    return gas

  def _update_braking(self, gas_pedal_force, stopping, long_active, v_ego=math.inf, driver_pedal=False,
                      force_offset=0.0, hill_brake=0.0):
    """Brake request; on Bosch-A harness cars also the minimum hold and the gas ramp after release (self.gas)."""
    if self.brake_edge is None:
      return update_honda_bosch_braking(self.bosch_braking, gas_pedal_force, stopping, long_active)
    if not self.coast_enabled:
      braking = self.brake_edge.update(gas_pedal_force, stopping, long_active, v_ego, self.accel)
      self.gas = self.brake_edge.limit_gas(self.gas)
      return braking
    coast_force = None
    coast_decel = self._coast_decel(v_ego) if not stopping and v_ego >= BOSCH_A_COAST_MIN_V else None
    if coast_decel is not None:  # None = this car's learner is not trusted or not plausible: coast is off (no table fallback)
      wind_factor = self.civic_learner.windfactor if self.civic_learner is not None else self.bosch_wind_factor
      coast_force = get_honda_bosch_coast_force(v_ego, wind_factor, coast_decel)
    braking = self.brake_edge.update(gas_pedal_force, stopping, long_active, v_ego, self.accel, coast_force,
                                     force_offset, hill_brake)
    self.gas = self.brake_edge.limit_gas(self.gas)
    was_coasting = self.coast_active
    self._update_coast(gas_pedal_force, stopping, long_active, v_ego, driver_pedal, braking, coast_force)
    self._update_soft_start(braking, stopping, coast_force, was_coasting, gas_pedal_force)
    self.coast_active = coast_force is not None and not braking and (
      gas_pedal_force < BOSCH_A_BRAKE_FORCE_ON or self.coast_in)
    return braking

  def _update_soft_start(self, braking, stopping, coast_force, was_coasting, gas_pedal_force):
    """Brake soft start (see BOSCH_A_COAST_SOFT_START_S). Only reached with the coast toggle on. A request that turns on out
    of a coast ramps self.accel from the coast force in accel terms to the request; the ramp is clipped between the two, so it
    is never harder than the request nor softer than its origin, and it ends at once if the request rises above it."""
    if not braking or coast_force is None:
      self.soft_start_s = 0.0
      return
    if self.soft_start_s == 0.0:
      if not (was_coasting and not stopping and self.accel > BOSCH_A_COAST_SOFT_START_SKIP):
        return
      # coast_force is in the force domain (accel + hill + wind); the ramp runs on the commanded accel
      self.soft_start_from = coast_force - (gas_pedal_force - self.accel)
    elif self.accel <= BOSCH_A_COAST_SOFT_START_SKIP:
      # not in Edward's code: a request that turns hard mid-ramp ends the ramp, so a hard brake is never delayed by it
      self.soft_start_s = 0.0
      return
    ramped = self.soft_start_from + (self.accel - self.soft_start_from) * min(
      self.soft_start_s / BOSCH_A_COAST_SOFT_START_S, 1.0)
    if self.accel >= ramped:
      self.soft_start_s = 0.0
      return
    self.accel = float(np.clip(ramped, min(self.accel, self.soft_start_from), max(self.accel, self.soft_start_from)))
    self.soft_start_s += self.brake_edge.dt

  def _coast_decel(self, v_ego):
    """Total zero-pedal decel for the brake edge: None (coast off) unless the learner's frozen decision (decided at load and at
    set_coast, CivicCoastLearner.freeze_plausible) is trusted and plausible over 8..32 m/s, then the live fit clamped to
    decel_max(v) (0.35 at 8 m/s .. 0.55 at 32). No per-drive speed coverage is required."""
    learner = self.coast_learner
    if learner is None:
      return None
    d = learner.coast_decel(v_ego)
    return None if d is None else clamp_decel(d, v_ego)

  def _update_coast_learner(self, CC, CS, gas_pedal_force):
    """Feed one tick to the coast learner: engaged coast (zero gas command, no brake) or a driver coast (not engaged)."""
    learner = self.coast_learner
    if learner is None:
      return
    no_pedals = not (CS.out.gasPressed or CS.out.brakePressed)
    if CC.longActive:
      gas_off = gas_pedal_force <= self.params.BOSCH_GAS_LOOKUP_BP[0] or self.gas <= 0.0 or self.coast_withhold
      zero_cmd = gas_off and not self.bosch_braking
    else:
      zero_cmd = True
    learner.update(CS.out.vEgo, CS.out.aEgo, self.pitch, self.pitch_valid, getattr(CS.out, "steeringAngleDeg", 0.0), no_pedals, zero_cmd)

  def _update_coast(self, gas_pedal_force, stopping, long_active, v_ego, driver_pedal, braking, coast_force):
    """Gas <-> coast hysteresis, the replay's D_M10 (docs/replays/2026-12-09-coast-replay.md). Gas counts as on when openpilot
    is active, not braking, the force is above the gas table's floor and the (ramped) gas is above zero. The first tick it is
    not, and the force is at or below coast_force + BOSCH_A_COAST_ENTRY_MARGIN, coast starts; it ends when braking starts,
    stopping, a pedal, speed <= 8 m/s, or the force passes coast_force + margin. Inside that band the gas is held at zero
    (coast_withhold)."""
    gas_on = long_active and not braking and gas_pedal_force > self.params.BOSCH_GAS_LOOKUP_BP[0] and self.gas > 0.0
    self.coast_withhold = False
    if not (long_active and v_ego > BOSCH_A_COAST_MIN_V and not driver_pedal) or braking or stopping or coast_force is None:
      self.coast_in = False
      self.coast_dwell_s = 0.0
      self.coast_guard_s = self.coast_guard_hold_s = 0.0
      return
    dt = self.brake_edge.dt
    if self.coast_guard_hold_s > 0.0:
      # blocked after a guard hand-back: the gas follows the lookup until the request really drops or the block runs out
      self.coast_guard_hold_s -= dt
      if self.coast_guard_hold_s < 0.5 * dt or self.accel <= self.coast_guard_accel - BOSCH_A_COAST_GUARD_CLEAR:
        self.coast_guard_hold_s = 0.0
      if self.coast_guard_hold_s > 0.0:
        self.coast_in = False
        self.coast_dwell_s = 0.0
        return
    if self.coast_in:
      self.coast_dwell_s += dt  # total time in coast, gas-off ticks included
    else:
      self.coast_dwell_s = 0.0
    if not self.coast_in:
      # Entry: the gas is off AND the request is at or below the coast band (a dip under the gas floor that the request climbs
      # out of again must not start a coast that ends at once).
      if not gas_on and gas_pedal_force <= coast_force + BOSCH_A_COAST_ENTRY_MARGIN:
        self.coast_in = True
    elif not gas_on:
      pass
    else:
      margin = BOSCH_A_COAST_DWELL_OVERRIDE_MARGIN if self.coast_dwell_s < BOSCH_A_COAST_DWELL_S else BOSCH_A_COAST_RESUME_MARGIN
      if gas_pedal_force > coast_force + margin:
        self.coast_in = False
      else:
        self.coast_withhold = True
    # Coast guard: the gas withheld while the car slows more than asked for GUARD_S is handed back to the lookup.
    if self.coast_withhold and self.coast_a_ego is not None and self.accel - self.coast_a_ego > BOSCH_A_COAST_GUARD_DEFICIT:
      self.coast_guard_s += dt
      if self.coast_guard_s >= BOSCH_A_COAST_GUARD_S - 1e-9:
        self.coast_withhold = False
        self.coast_in = False
        self.coast_dwell_s = 0.0
        self.coast_guard_s = 0.0
        self.coast_guard_hold_s = BOSCH_A_COAST_GUARD_HOLD_S
        self.coast_guard_accel = self.accel
    else:
      self.coast_guard_s = 0.0
