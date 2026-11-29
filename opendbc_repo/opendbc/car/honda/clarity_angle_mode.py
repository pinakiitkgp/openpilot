"""Clarity angle mode: openpilot sends a steering-wheel angle target in 0xE4 to the angle-mode EPS build, protocol v2 only
(build 0x0B on; meps/protocol.py, rwd-xray lab/audit_fable_20261121/v2/PROTOCOL_V2.md). The v1 builds 0x04-0x0A are no
longer supported (eps_cal_status faults "unsupported_build").

Chosen at startup by the setting ANGLE_MODE_PARAM (Night Star / Galaxy row "Angle Mode", default on): card's startup
hook (openpilot starpilot/car/honda/clarity_angle_mode.py) calls apply_angle_mode, which on a Clarity with modified EPS
firmware sets HondaFlags.CLARITY_ANGLE_MODE and steerControlType = angle. Off, or any other car: nothing changes (torque
mode, CleanPTM request). On a Clarity whose EPS is not the angle build, the 0x6A4 interlock never reports ready, so
openpilot faults and sends no steering: turn the setting off on any other EPS firmware.

0xE4 in angle mode (every frame, 100 Hz):
  byte 3   = AUTH << 4 | MODE 1 (meps_protocol.byte3_v2), always, so the EPS switches to angle mode at LKAS idle; AUTH 15
           = full authority, lowered while the driver overrides (AuthorityRamp)
  bytes 0-1, byte 2 bit 7 (request), byte 2 bit 5 (angle payload): the target, only while the EPS reports in 0x6A4 that
           it runs MODE 1 (eps_cal_status.EpsCalStatus.angle_ready) and lateral is active. Otherwise all zero: an EPS in
           stock mode would read bytes 0-1 as a torque.
Panda (safety bit HondaSafetyFlags.CLARITY_ANGLE, honda.h): while lateral is not allowed, or the request and payload bits
  are not both set, bytes 0-1 and both bits must be 0 (a target of 0 steers to centre). Steering: the standard angle rule
  of the other angle brands, |target| <= the 3.6 m/s^2 angle (std_angle_limit) and per-frame step <= the 3.6 m/s^3 jerk
  step (std_angle_step), at speed - 1 m/s, with the last target reset to the measured angle after a blocked frame or
  while not steering. No exemptions: the sender applies the same limits to every frame.
Units: bytes 0-1 = the EPS's own 0x14A STEER_ANGLE raw value (0.1 deg/bit, raw = -10 * CS.steeringAngleDeg).

Limits (all inside the EPS's own, so its jump-reject fault and its clamps never act in normal driving):
  - per-frame step <= 0.6 x the EPS jump threshold (4 deg/10 ms below 5 m/s, 1 deg/10 ms from 15 m/s; the EPS
    allows 0.8 x at the worst frame spacing) and <= 0.9 x the EPS reference slew (5 m/s^3 lateral jerk, 170 deg/s cap)
  - the target moves as a rate- and acceleration-limited trajectory (v2, 11-18 first drive): rate <= TARGET_RATE(v),
    acceleration <= TARGET_ACCEL(v) (~1.5 x the wheel acceleration openpilot produced hands-off in torque mode, p99),
    braking ahead of the target (sqrt(2*A*error)) so it never overshoots. The angle loop follows its target closely and
    is silent, so without this every model wobble and every re-engage reached the wheel at up to 160 deg/s in 10 ms
    (v1: 0.5 s at 10 deg/s, then the full step limit -> the "snap" after an override, route 000000e7).
  - the Steering Angle Rate Limit setting (HondaEpsAngleRateLimit, deg/s, 0 = off; CarController passes it) lowers the
    rate cap further; the angle lateral controller itself only converts curvature to angle (rack map / VGR)
  - engage (request rises, e.g. after a driver override): the trajectory starts at the measured angle AND the measured
    wheel rate, and its rate/acceleration limits ramp from ENGAGE_FLOOR to full over the engage time, so control fades
    in. The engage time is the Override Fade Up setting (HondaOverrideFadeUpSecs, Night Star; CarController passes it),
    ENGAGE_S without settings; 0 = full limits at once (still starting from the wheel, still acceleration-limited)
  - |desired| <= panda's 3.6 m/s^2 angle (the 0x0B EPS clamps at the same table at v - 1 m/s); the sent angle never
    moves more than panda's 3.6 m/s^3 jerk step per frame
  - not active: the target is the measured angle (the Tesla pattern), so the first target the EPS sees equals its own
    angle. lat_active is CarController's modified-EPS lkas_active, which drops while the driver overrides (same press
    detector and yield as torque mode), so a press ends the request and the next engage restarts from the wheel.
"""
from collections import deque

import numpy as np

from opendbc.car import DT_CTRL
from opendbc.car import structs
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.honda.angle_profiles import AngleProfile, angle_profile, own_geometry, safety_param_bits, vm_angle_limit
from opendbc.car.honda.values import CAR, HondaFlags, HondaSafetyFlags, is_angle_image

ANGLE_MODE_PARAM = "HondaClarityAngleMode"   # BOOL, default "1" (params_keys.h); read once at startup
ANGLE_PAYLOAD = 0x20          # byte 2 bit 5 (DBC SET_ME_X00 holds byte 2 bits 6:0)
RAW_PER_DEG = -10.0           # 0x14A STEER_ANGLE factor is -0.1

# EPS limits (angle_ref.py v3: JUMP, SLEW, AMAX), speed m/s
_V = [0., 5., 8., 10., 12., 15., 20., 25., 30.]
EPS_JUMP_DEG = [4.0, 4.0, 3.1, 2.5, 1.9, 1.0, 1.0, 1.0, 1.0]                     # per 10 ms
EPS_SLEW_DEG_S = [170.0, 170.0, 170.0, 143.9, 103.1, 69.7, 43.8, 31.8, 25.3]
ANGLE_STEP_DEG = [min(0.6 * j, 0.9 * s * DT_CTRL) for j, s in zip(EPS_JUMP_DEG, EPS_SLEW_DEG_S, strict=True)]
AMAX_V = [5., 8., 10., 12., 16., 20., 25., 30.]
EPS_AMAX_DEG = [379., 160., 109., 80.3, 50.0, 35.3, 25.7, 20.4]
ANGLE_MAX_FRAC = 0.95
# panda's limits (honda.h honda_angle_accel_limit), the standard angle rule of the other angle brands: 3.6 m/s^2 lateral
# accel and 3.6 m/s^3 lateral jerk (opendbc car/lateral.py MAX_LATERAL_ACCEL / MAX_LATERAL_JERK), with the angle for a
# lateral acceleration from the EPS's own clamp table (0.9 x EPS_AMAX_DEG = 3.6 m/s^2), 1/v^2 below 5 and above 30 m/s,
# capped at STEER_ANGLE_MAX. Panda evaluates them at speed - 1 m/s, openpilot at v_ego, so openpilot stays inside.
STD_ACCEL_SCALE = 0.9
STEER_ANGLE_MAX = 500.0       # deg (panda HONDA_ANGLE_MAX); the logged wheel reached 439
# Linear-angle EPS (build 0x0C on): the same 3.6 m/s^2 limit in the EPS's rack-linear units (0x6A2), i.e. the published
# limit above converted through the firmware VGR map, at the EPS clamp table's knots. Generated with panda's copy
# (honda.h honda_angle_accel_limit_linear) by rwd-xray lab/clarity/CLARITY_ANGLE_MODE_0x0C_20261122/gen_linear_limit.py;
# the EPS clamp is never tighter. 1/v^2 above 80 m/s.
# understeer (cautious second car, owner's car), same method (rwd-xray shared notes CLARITY_ARAGON_UNDERSTEER.md)
LINEAR_SPREAD_KUS = (0.00049, 0.00062)
LINEAR_LIMIT_V = [1.0, 4.13, 4.25, 4.5, 4.75, 5., 8., 10., 12., 16., 20., 25., 30., 32.5, 35., 37.5, 40., 45., 50., 60., 80.]
LINEAR_LIMIT_DEG = [578.36, 578.30, 546.10, 486.34, 434.20, 390.11, 156.61, 102.65, 73.63, 44.91, 31.47, 22.85, 18.15,
                    15.45, 13.35, 11.64, 10.22, 8.05, 6.52, 4.53, 2.56]
STEER_ANGLE_MAX_LINEAR = 578.4   # deg (panda HONDA_ANGLE_MAX_LINEAR)
# target trajectory (v2): rate and acceleration limits by speed, engage fade
_VT = [0., 5., 10., 15., 20., 30.]
TARGET_RATE_DEG_S = [150., 150., 100., 60., 40., 25.]
TARGET_ACCEL_DEG_S2 = [450., 600., 450., 300., 225., 180.]    # 1.5 x torque-mode hands-off p99 (11-15 route)
# City straight-line micro-twitch damping: eases accel only at low speed near center with small target error,
# leaving curves (|angle| >= 10 deg or |err| >= 3 deg) and highway speeds (>= 15 m/s) at full authority.
CITY_STRAIGHT_MAX_V = 15.0
CITY_STRAIGHT_MAX_ANGLE_DEG = 10.0
CITY_STRAIGHT_ERR_BP = [0.5, 3.0]
CITY_STRAIGHT_ACCEL_SCALE = [0.25, 1.0]
ENGAGE_S, ENGAGE_FLOOR = 1.5, 0.15    # limits ramp 15% -> 100% after the request rises; ENGAGE_S = default engage time
# Protocol v3 override smoothing. Data: owner's CR-V A220 0x0E, 11-27 drives 00000022 / 26 / 2f (37 overrides) and 11-28
# drives 00000033-36 (117 overrides, almost all on straight roads at 20-40 mph, Always On Lateral with stock cruise).
#
# Pre-yield ease: YIELD drops the loop's authority to 0 in one step, after the loop held the wheel against the driver's
# torque rising to the threshold, so the wheel jumped 2-8 deg in 0.2 s (11-28: median 3 deg, 6-8 deg on route 36). The
# angle loop gave ~1 deg per 900 counts before the press (route 33 seg 8), so between PRE_YIELD_START_FRACTION of the
# press threshold and the threshold the loop's effort eases to PRE_YIELD_MIN_EFFORT: at 0.3 the wheel gives ~3-4 deg as
# the driver leans in, about the size of the jump, instead of sitting still until the binary YIELD.
# Hands-on torque without a press sat at >= 0.5 of the threshold in 2-9% of straight-road frames (route 36 the most), so
# the ease is felt as a softer wheel while the driver holds against the plan, which is the driver steering anyway.
# Curve safety: only near center (PRE_YIELD_ANGLE_BP) and on a straight plan (PRE_YIELD_LAT_ACCEL_BP); hands-off column
# torque at 0-5 deg (route 000000ea p99.9 991 of 1560) eases to 0.81 at most, and the full YIELD comes at the threshold.
PRE_YIELD_START_FRACTION = 0.5
PRE_YIELD_MIN_EFFORT = 0.3
PRE_YIELD_ANGLE_BP = [10., 15.]   # |wheel angle| deg: full ease below the first, none from the second
# Handback return cap: after a release on a straight road openpilot walked the wheel 2-6 deg back to its plan in ~0.7 s
# (8-10 deg/s at 35-40 mph) and the driver pressed again ~1 s later, 9 times in 24 s on route 33 seg 8. The effort fade
# cannot slow that: the EPS angle loop is stiff, so the wheel follows the blended target and the blend converges in ~0.2 s;
# the trajectory's rate is what sets the return. So on a straight plan the return rate starts at HANDBACK_JERK (lateral
# jerk, m/s^3, through panda's vehicle model: ~2.6 deg/s at 40 mph, ~16 deg/s at 15 mph) and opens to the normal limit
# over HANDBACK_RAMP_S, quadratically, so a 3-6 deg gap closes in ~1-1.4 s instead of 0.7 s (at 40 mph: 4 deg/s at
# 0.5 s, 8 deg/s at 1 s). The lateral cost is small: 4 deg held ~0.5 s longer is ~0.3 m/s^2 for 0.5 s at 40 mph.
# Curve safety: the cap opens fully as the plan's lateral acceleration rises through HANDBACK_STRAIGHT_LAT_ACCEL_BP, and
# once opened it never closes during that handback (carcontroller latches it). At highway speed a degree is worth more
# lateral acceleration, so the cap never drops below the release gap / HANDBACK_MAX_RETURN_S: any gap closes in ~1.5 s.
HANDBACK_JERK = 0.25                 # m/s^3
HANDBACK_MAX_RETURN_S = 1.5
STD_ANGLE_STEP_JERK = 3.6            # m/s^3 that std_angle_step encodes (panda's jerk step)
HANDBACK_RAMP_S = 2.5
HANDBACK_STRAIGHT_LAT_ACCEL_BP = [0.3, 0.6]
# Low-speed turn exits: under LOW_SPEED_HOLD_MAX_V the plan unwound a turn and overshot to the other side while the
# driver held the wheel (route 35 seg 1: +8 deg held, plan -18 deg at 10 mph), and every release snapped the wheel 20-40
# deg toward it. While the plan is more than LOW_SPEED_HOLD_GAP_DEG from the wheel the yield is kept up to LOW_SPEED_HOLD_S
# after the driver's press ends (the release still comes at once when plan and wheel agree). Curve safety: never at or
# above LOW_SPEED_HOLD_MAX_LAT_ACCEL measured (yaw rate x speed), never above LOW_SPEED_HOLD_MAX_V.
LOW_SPEED_HOLD_MAX_V = 6.0           # m/s (13 mph)
LOW_SPEED_HOLD_GAP_DEG = 10.0
LOW_SPEED_HOLD_S = 0.75
LOW_SPEED_HOLD_MAX_LAT_ACCEL = 1.0   # m/s^2
# Low-speed let-go (11-29): the turn-exit hold above, and carstate skipping the self-centering catch under
# LOW_SPEED_HOLD_MAX_V, assume the wheel is coming out of a turn the plan is leaving too. A driver who lets go mid-turn
# looks the same on torque and gap, and got up to 1.6 s with no steering (11 mph 90 deg turn: 59 deg lost). The plan tells
# them apart: at a turn exit it unwinds too (route 35 segs 28-30: 64-243 deg/s toward center) or sits on the other side
# (seg 1: wheel +8, plan -16); mid-turn it holds or tightens the turn on the wheel's side, asking for more than the wheel
# has (route 35 seg 30, 4.6 s: wheel 181, plan 234 deg and rising, re-grabbed 0.6 s later). Then openpilot takes it back.
PLAN_UNWIND_WINDOW_S = 0.3
PLAN_UNWIND_MIN_RATE = 5.0           # deg/s toward center
PLAN_TURN_MARGIN_DEG = 2.0           # beyond the angle offset (~1.4 deg on the CR-V)


def unwind_catch_active(in_curve: bool, v_ego: float, plan_holding_turn: bool) -> bool:
  """carstate's self-centering catch (modified_eps.angle_v3_unwinding) applies in curves, above LOW_SPEED_HOLD_MAX_V, and
  below it while the plan still holds the turn; low-speed turn exits are left to LowSpeedReleaseHold."""
  return in_curve or v_ego >= LOW_SPEED_HOLD_MAX_V or plan_holding_turn


class PlanTurnTracker:
  """True while the plan asks for more turn than the wheel has, on the wheel's side, and is not unwinding itself."""
  def __init__(self):
    self.plan = deque(maxlen=int(round(PLAN_UNWIND_WINDOW_S / DT_CTRL)) + 1)
    self.holding_turn = False

  def reset(self) -> bool:
    self.plan.clear()
    self.holding_turn = False
    return False

  def update(self, plan_deg: float, wheel_deg: float) -> bool:
    plan_deg, wheel_deg = float(plan_deg), float(wheel_deg)
    self.plan.append(plan_deg)
    span = (len(self.plan) - 1) * DT_CTRL
    rate = (self.plan[-1] - self.plan[0]) / span if span > 0.0 else 0.0
    plan_unwinding = plan_deg * rate < 0.0 and abs(rate) >= PLAN_UNWIND_MIN_RATE
    self.holding_turn = (plan_deg * wheel_deg > 0.0 and abs(plan_deg) > abs(wheel_deg) + PLAN_TURN_MARGIN_DEG and
                         not plan_unwinding)
    return self.holding_turn


# Curves never lose effort to comfort shaping (owner, 11-28). Highway curves sit at small wheel angles (4 deg = 0.9 m/s^2
# at 35 m/s), so the angle limit alone does not find them; the plan's lateral acceleration does.
# - pre-yield ease: none once the plan reaches PRE_YIELD_LAT_ACCEL_BP[1]
# - handback: Override Fade Up ramps the effort from 0 after every release and engage, and a wheel let go in a curve
#   unwinds during it. From CURVE_LAT_ACCEL_BP the ramp shortens to CURVE_FADE_UP_S (never longer than the setting), and
#   from CURVE_LAT_ACCEL_BP[1] there is no effort ramp at all (curve_hold): the trajectory starts at the wheel, so full
#   effort at once holds the wheel where the driver left it, then walks it to the plan inside the (still faded) rate and
#   accel limits; the EPS's own authority slew softens the catch. Model (30 deg city curve, let go 4 deg short): the
#   wheel unwound 6.6 deg with the 1.25 s ramp, 4.0 with 0.5 s, 1.2 with the hold.
PRE_YIELD_LAT_ACCEL_BP = [0.5, 1.0]   # m/s^2: full ease below the first, none from the second
CURVE_LAT_ACCEL_BP = [1.0, 2.0]       # m/s^2: the setting below, CURVE_FADE_UP_S from
CURVE_FADE_UP_S = 0.5


def pre_yield_effort(driver_torque: float, threshold: float, angle_deg: float, plan_lat_accel: float) -> float:
  """Effort scale (PRE_YIELD_MIN_EFFORT..1) for the angle loop as the driver's torque nears the press threshold; 1 in a
  curve (by wheel angle or by the plan's lateral acceleration)."""
  if threshold <= 0.0:
    return 1.0
  ease = float(np.interp(abs(driver_torque) / threshold, [PRE_YIELD_START_FRACTION, 1.0], [0.0, 1.0 - PRE_YIELD_MIN_EFFORT]))
  ease *= float(np.interp(abs(angle_deg), PRE_YIELD_ANGLE_BP, [1.0, 0.0]))
  ease *= float(np.interp(abs(plan_lat_accel), PRE_YIELD_LAT_ACCEL_BP, [1.0, 0.0]))
  return 1.0 - ease


def curve_hold(plan_lat_accel: float) -> bool:
  """A curve tight enough that the handback holds at full effort at once (no effort ramp)."""
  return abs(plan_lat_accel) >= CURVE_LAT_ACCEL_BP[-1]


def handback_fade_s(fade_up_s: float, plan_lat_accel: float) -> float:
  """The effort ramp (s) after a release or engage: the setting on a straight road, shortened to CURVE_FADE_UP_S in a
  curve. Never increases with lateral acceleration. 0 (setting off) stays 0."""
  if fade_up_s <= 0.0:
    return 0.0
  return float(np.interp(abs(plan_lat_accel), CURVE_LAT_ACCEL_BP, [fade_up_s, min(fade_up_s, CURVE_FADE_UP_S)]))


def handback_rate_cap(v_ego: float, since_release_s: float, plan_lat_accel: float, gap_deg: float, linear: bool = False,
                      profile: "AngleProfile | None" = None) -> float:
  """Cap (deg/s) on the trajectory's return to the plan after a v3 release: HANDBACK_JERK on a straight plan, opening
  quadratically to the sender's normal rate limit over HANDBACK_RAMP_S or as the plan's lateral acceleration rises. 0 = no
  cap (fully open). Never below gap_deg (wheel - plan at the release) / HANDBACK_MAX_RETURN_S."""
  opened = max(min(1.0, since_release_s / HANDBACK_RAMP_S) ** 2,
               float(np.interp(abs(plan_lat_accel), HANDBACK_STRAIGHT_LAT_ACCEL_BP, [0.0, 1.0])))
  if opened >= 1.0:
    return 0.0
  step_rate = std_angle_step(v_ego, linear, profile) / DT_CTRL          # panda's 3.6 m/s^3 jerk as deg/s
  full = min(float(np.interp(v_ego, _VT, TARGET_RATE_DEG_S)), min(float(np.interp(v_ego, _V, ANGLE_STEP_DEG)) / DT_CTRL, step_rate))
  base = min(full, max(step_rate * HANDBACK_JERK / STD_ANGLE_STEP_JERK, abs(gap_deg) / HANDBACK_MAX_RETURN_S))
  return base + (full - base) * opened


class LowSpeedReleaseHold:
  """Keeps a v3 yield up to LOW_SPEED_HOLD_S after the driver's press ends while, at low speed and low measured lateral
  acceleration, the plan is still far from where the driver left the wheel (low-speed turn exits)."""
  def __init__(self):
    self.held_s = 0.0
    self.armed = False

  def update(self, pressed: bool, lat_active: bool, v_ego: float, wheel_deg: float, plan_deg: float,
             measured_lat_accel: float, plan_holding_turn: bool = False) -> bool:
    if not lat_active:
      self.held_s, self.armed = 0.0, False
      return False
    if pressed:
      self.held_s, self.armed = 0.0, True
      return False
    # never while the plan still holds the turn (PlanTurnTracker): that is a let-go mid-turn, not a turn exit
    hold = (self.armed and not plan_holding_turn and v_ego < LOW_SPEED_HOLD_MAX_V and
            abs(measured_lat_accel) < LOW_SPEED_HOLD_MAX_LAT_ACCEL and
            abs(float(wheel_deg) - float(plan_deg)) > LOW_SPEED_HOLD_GAP_DEG and self.held_s < LOW_SPEED_HOLD_S - 1e-6)
    if hold:
      self.held_s += DT_CTRL
    else:
      self.armed = False   # once released, it stays released until the next press
    return hold
RAW_MAX = 32767
# authority ramp: while the driver overrides, the request stays up and the loop's authority drops
# to AUTH_MIN at once (route 000000ed: HKG's 17-frame fade pulled the wheel toward center under the driver's hands); after
# the release (and on every engage) it climbs back over Override Fade Up: the setting is the time, 0 = full at once.
AUTH_MIN = 0.0
# With the authority hold the authority ramp gives the soft hand-back, so the target's
# rate/accel limits are full at once (owner's drives f4/f7 on 0x09: Fade Up giving a 1.25 s authority climb with the
# target going straight back to the plan felt best; a ~1 s target fade lagged the model after a release, route ed).
HOLD_LIMITS_FADE_S = 0.0
# Stock 0xE4 byte 2 engage arm (E4 field map 11-15, FUN_2940A / FUN_294BE / FUN_29554), sent with the authority hold:
# bits 3:2 = 2 with bit 6 = the Clarity camera's own arm (0xC8): the stock LKAS torque fade ramps in over 0.10 s and out
# over 0.50 s, instead of 1.02 s / 1.02 s with byte 2 = 0. While the driver yields, bits 3:2 = 1: the stock abort, LKAS
# torque fade to 0 within 2 ms, state 3 -> 4 -> 1; it re-arms over 0.10 s once the bits go back to 2 (request up throughout).
# Why: with the request held up the stock inner rate loop stays engaged at R5 = 0 and brakes the driver's wheel motion
# (-Kp*R6, 120-340 counts of assist while the wheel moves); dropping the request instead leaves it for the 1.02 s stock
# fade. Emulator (lab/clarity/OVERRIDE_TUNE_20261121, hoAB2): LKAS term 0 during a press (stock LKAS-off feel),
# press/release steps below the hold alone, no lockout, STEER_STATUS stays NORMAL. Bit 6 stays set (its falling edge while
# engaged re-ramps, FUN_29646). Sent only with the request: a full disengage keeps the usual arm-1 release (1.02 s).
# Panda's angle rule reads only bits 7 and 5.
E4_ARM2 = 0x48         # SET_ME_X00 (byte 2 bits 6:0): bit 6 | bits 3:2 = 2
E4_ARM2_ABORT = 0x44   # bit 6 | bits 3:2 = 1


def stock_arm_bits(hold: bool, yielding: bool) -> int:
  """0xE4 byte 2 arm bits (SET_ME_X00 units) for the authority hold; 0 = openpilot's usual byte 2 (arm 1)."""
  if not hold:
    return 0
  return E4_ARM2_ABORT if yielding else E4_ARM2
# The hold is the setting HondaClarityAngleHoldOverride (ModifiedEpsSettings.angle_hold_override, default on).
# AUTH_MIN is 0 because of the STOCK EPS override lockout (11-19, build 0x07 investigation): FUN_28D5A flags a driver
# override when |T_comp| >= 1536 (cal 0x1375C) for 50 ticks; FUN_2A994 then latches LKAS off (0xFFF879C9 3 -> 1) if the
# LKAS command stays > 44 for 100 more ticks, and only clears after <= 44 for 1000 ticks (2 s). With a 0.1 floor the
# loop's output stayed above 44 and the hold locked out (emulator seg 36, hands-off tracking 1.75 -> 3.39 deg). With the
# floor at 0 (CUT 15 while yielding) the command fades under 44: no lockout in the emulator (hand KD 30, 8 segments,
# tracking 1.75 deg) and re-engage wheel acceleration 435 -> 321 median vs dropping the request; the wheel gets back to
# the path more slowly (error 1 s after release 0.5 -> 1.8 deg). The stock override fade (FUN_29CAE) zeroes LKAS above
# 1536 anyway, so there is no assist during a hard press either way.


def angle_build(CP) -> bool:
  """An EPS image that can run angle mode. The Clarity: any modified image (the 0x6A4 interlock finds out which build it
  is). A car with an angle profile (angle_profiles.py): only an angle PTM image, which reports '+' in both separator
  slots (39990+TJB+A220); its torque PTM image (39990-TJB,A220) keeps torque mode whatever the setting says."""
  if not CP.flags & HondaFlags.EPS_MODIFIED:
    return False
  if CP.carFingerprint == CAR.HONDA_CLARITY:
    return True
  return angle_profile(CP) is not None and angle_image(CP)


def angle_image(CP) -> bool:
  return any(fw.ecu == "eps" and is_angle_image(fw.fwVersion) for fw in CP.carFw)


def apply_angle_mode(CP, requested: bool):
  """Startup choice. Only a Clarity on modified EPS firmware, or a car with an angle profile on its angle PTM image, can
  run the angle build; every other car is untouched."""
  if angle_image(CP) and not (requested and angle_build(CP)):
    # an angle image with angle mode off runs its STOCK torque mode (v2 MODE 0): stock tune (interface.py), and no
    # modified-EPS behaviour anywhere (steer maps, PTM calibration, thresholds, controller)
    CP.flags &= ~HondaFlags.EPS_MODIFIED.value
  if requested and angle_build(CP):
    CP.flags |= HondaFlags.CLARITY_ANGLE_MODE.value
    CP.steerControlType = structs.CarParams.SteerControlType.angle
    # panda's angle rule (honda.h HONDA_PARAM_ANGLE), the standard angle rule: request/payload/target only while lateral
    # is allowed, |target| within the 3.6 m/s^2 angle, per-frame steps within the 3.6 m/s^3 jerk step, the first target
    # within one step of the wheel
    CP.safetyConfigs[-1].safetyParam |= HondaSafetyFlags.CLARITY_ANGLE.value
    profile = angle_profile(CP)
    if profile is not None:
      # a profile car (linear from the start, 0x6A2 the RX check): panda's vehicle-model row, in param bits 15:13. The
      # EPS publishes wheel degrees at the on-center ratio, so the vehicle model starts paramsd at that ratio (the
      # CarSpecs ratio of a VGR rack is not it: the RDX's 11.95 against 16.2 learned).
      CP.safetyConfigs[-1].safetyParam |= safety_param_bits(profile)
      CP.steerRatio = own_geometry(CP).steer_ratio  # the platform's own ratio (rows may be shared)
    # as the other angle cars (torque_data/override.toml): maxLateralAccel is the angle-mode limit the UI torque bar's
    # lateral-acceleration estimate is scaled to. The torque-mode value (0.32, the Accord's measured max via substitute.toml)
    # pegs the bar at a tenth of what openpilot can command; controls clip lateral accel at ISO_LATERAL_ACCEL (3.0, no roll).
    # Nothing else reads it in angle mode (the torque controller is not used, controls use their own limit).
    CP.maxLateralAccel = ISO_LATERAL_ACCEL
    # every angle build steers down to standstill (the proof gates' parking cases); an angle image keeps the stock tune
    # (interface.py), which may carry a stock minimum steer speed, so angle mode sets these itself
    CP.steerAtStandstill = True
    CP.minSteerSpeed = -1.0
  return CP


# Angle images whose 0xE4 byte 2 arm/abort field is the Clarity A020's (rwd-xray, 11-24). SH-2A family (build 0x0D,
# lab/ptm-family/SH2A_0x0D_PORTS_20261123/abort): instruction for instruction with only addresses relocated -- byte 2 bit
# extraction, latch -> record copy, arm select, abort to state 4, release type, bit 6 edges, hold flag, ramp counts
# (1024/1024/32/100/500/1024); a press with the abort bits drops LKAS (3 -> 4 -> 1) and disarms the stock steering-overspeed
# monitor (DTC 0x20) 4-5 ms after the first abort frame, re-arms 0.10 s after the release. TJB/THR/T5R
# (lab/ptm-family/THR_0x0C_PORTS_20261122/smoke/E4_ARM_ABORT_TJB_THR_T5R_20261124.md) and V850 TG7/T6Z
# (lab/pilot-tg7/ANGLE_V850_0x0C_20261123/armabort): same field and arm table; the abort cuts output in one step (1-2 ms,
# the stock release step on V850) instead of the Clarity's 32 ms ramp, re-engage ~0.10 s. All emulator-proven on the
# release images, no fault or lockout. Keyed by image, not fingerprint: torque images keep arm bits 0. Not the Accord
# (TVA): it aborts only with the request bit off, so request + 0x44 holds there instead.
STOCK_ARM_IMAGES = (b'39990+TBA+C020\x00\x00', b'39990+TBA+C120\x00\x00', b'39990+TBA+A030\x00\x00', b'39990+TEG+A010\x00\x00',
                    b'39990+TGG+A120\x00\x00', b'39990+TEA+H020\x00\x00', b'39990+TLA+A040\x00\x00', b'39990+TXM+A040\x00\x00',
                    b'39990+TLA+A220\x00\x00',
                    b'39990+TJB+A220\x00\x00', b'39990+THR+A020\x00\x00', b'39990+T5R+C030\x00\x00',
                    b'39990+TG7+A070\x00\x00', b'39990+TG7+A060\x00\x00', b'39990+T6Z+A110\x00\x00')


def stock_arm_bits_supported(CP) -> bool:
  """The stock 0xE4 byte 2 engage-arm field (stock_arm_bits): traced on the Clarity's A020 (E4 field map 11-15) and shown
  identical on every angle image in STOCK_ARM_IMAGES (SH-2A, TJB/THR/T5R, V850 TG7/T6Z). Torque images and unchecked EPS
  images get no arm bits."""
  if CP.carFingerprint == CAR.HONDA_CLARITY:
    return True
  return any(fw.ecu == "eps" and fw.fwVersion in STOCK_ARM_IMAGES for fw in CP.carFw)


def angle_mode(CP) -> bool:
  return bool(CP.flags & HondaFlags.CLARITY_ANGLE_MODE)


def std_angle_limit(v_ego: float, linear: bool = False, profile: AngleProfile | None = None) -> float:
  """The 3.6 m/s^2 steering-wheel angle (deg), panda's absolute limit at this speed (linear: in rack-linear units; a
  profile: panda's vehicle-model row for that car, angle_profiles.vm_angle_limit)."""
  v = max(float(v_ego), 1.0)
  if profile is not None:
    return vm_angle_limit(v, profile)
  if linear:
    lim = float(np.interp(v, LINEAR_LIMIT_V, LINEAR_LIMIT_DEG)) if v <= LINEAR_LIMIT_V[-1] else \
          LINEAR_LIMIT_DEG[-1] * (LINEAR_LIMIT_V[-1] / v) ** 2
    # panda's car-to-car spread scaling (honda.h honda_angle_accel_limit_linear): a second Clarity understeers less
    lim *= (1.0 + LINEAR_SPREAD_KUS[0] * v * v) / (1.0 + LINEAR_SPREAD_KUS[1] * v * v)
    return min(lim, STEER_ANGLE_MAX_LINEAR)
  if v < AMAX_V[0]:
    lim = STD_ACCEL_SCALE * EPS_AMAX_DEG[0] * (AMAX_V[0] / v) ** 2
  elif v > AMAX_V[-1]:
    lim = STD_ACCEL_SCALE * EPS_AMAX_DEG[-1] * (AMAX_V[-1] / v) ** 2
  else:
    lim = STD_ACCEL_SCALE * float(np.interp(v, AMAX_V, EPS_AMAX_DEG))
  return min(lim, STEER_ANGLE_MAX)


def std_angle_step(v_ego: float, linear: bool = False, profile: AngleProfile | None = None) -> float:
  """Per-frame step (deg) from the 3.6 m/s^3 jerk limit: jerk = accel = 3.6, so the 3.6 m/s^2 angle per second."""
  return std_angle_limit(v_ego, linear, profile) * DT_CTRL


def angle_limit(v_ego: float, linear: bool = False, profile: AngleProfile | None = None) -> float:
  # 0.95 x the EPS's 4.0 m/s^2 table (inside the 0x0B 3.6 clamp only below 5 m/s, where 1/v^2 takes over) and never past
  # panda's 3.6 m/s^2 angle
  if profile is not None:   # panda's row; each profile car's EPS clamp is never tighter (angle_profiles.py)
    return std_angle_limit(v_ego, True, profile)
  if linear:   # the 0.95 x 4.0 table only binds below 5 m/s, where the 1/v^2 panda limit is tighter anyway
    return std_angle_limit(v_ego, True)
  return min(ANGLE_MAX_FRAC * float(np.interp(v_ego, AMAX_V, EPS_AMAX_DEG)), std_angle_limit(v_ego))


def angle_to_raw(angle_deg: float) -> int:
  return int(max(-RAW_MAX, min(RAW_MAX, round(angle_deg * RAW_PER_DEG))))


class AngleModeSender:
  """Turns actuators.steeringAngleDeg into the 0xE4 angle payload. update() returns (raw, request, payload_bit).
  profile: a profile car's angle profile (angle_profiles.py): linear from the start, limits from panda's row for it."""
  def __init__(self, profile: AngleProfile | None = None):
    self.profile = profile
    self.apply_angle = 0.0
    self.apply_rate = 0.0
    self.active_frames = 0
    self.sent_active = False
    self.linear = profile is not None   # linear-angle EPS (0x0C on): desired / measured / limits are rack-linear (CarController sets it)
    self.out_angle = 0.0      # the angle actually sent (= apply_angle once the effort fade is done)

  def update(self, lat_active: bool, desired_deg: float, measured_deg: float, v_ego: float,
             angle_ready: bool, measured_rate_deg_s: float = 0.0, engage_s: float = ENGAGE_S,
             rate_limit_deg_s: float = 0.0, effort_fade: bool = True, effort_scale: float = 1.0,
             handback_rate_deg_s: float = 0.0) -> tuple[int, bool, int]:
    active = bool(lat_active and angle_ready)
    if active and not self.sent_active and abs(float(measured_deg)) > std_angle_limit(v_ego, self.linear, self.profile):
      # no engage while the wheel is beyond panda's 3.6 m/s^2 angle: the first target must be within one step of the
      # wheel and inside the limit, so panda would block every frame (the Hyundai EV9 path gates the request the same
      # way). CarController reports the dropped request to the loop-running interlock, so it does not count.
      active = False
    if not active:
      self.apply_angle, self.apply_rate = float(measured_deg), float(measured_rate_deg_s)
      self.out_angle = float(measured_deg)
      self.active_frames, self.sent_active = 0, False
      return 0, False, 0
    lim = angle_limit(v_ego, self.linear, self.profile)
    # clamp the target, not the output, so the output still moves along the limited trajectory (from a measured angle
    # above the clamp it walks down to it instead of jumping, which the EPS would reject)
    target = float(np.clip(float(desired_deg), -lim, lim))
    if self.sent_active and self.active_frames == 0 and self.apply_rate * (target - self.apply_angle) <= 0.0:
      # first frame after a v3 YIELD (sender_follow): the wheel's rate is carried over so the trajectory starts with the
      # wheel, but a wheel moving AWAY from the plan (self-centering out of a curve) is not carried on: it would keep the
      # trajectory unwinding 1-2 deg past the release (11-28 audit). Toward the plan it is kept, eased by accel_max.
      self.apply_rate = 0.0
    fade =1.0 if engage_s <= 0.0 else min(1.0, ENGAGE_FLOOR + (1.0 - ENGAGE_FLOOR) * self.active_frames * DT_CTRL / engage_s)
    # step: 0.6 x the EPS jump threshold and panda's jerk step (the 3.6 m/s^3 standard)
    step = min(float(np.interp(v_ego, _V, ANGLE_STEP_DEG)), std_angle_step(v_ego, self.linear, self.profile))
    rate_cap = min(float(np.interp(v_ego, _VT, TARGET_RATE_DEG_S)), step / DT_CTRL)
    if rate_limit_deg_s > 0.0:                # Steering Angle Rate Limit (Night Star / Galaxy), 0 = off
      rate_cap = min(rate_cap, rate_limit_deg_s)
    rate_max = fade * rate_cap
    if handback_rate_deg_s > 0.0:             # handback_rate_cap: a straight-road return to the plan after a v3 release
      rate_max = min(rate_max, handback_rate_deg_s)
    accel_max = fade * float(np.interp(v_ego, _VT, TARGET_ACCEL_DEG_S2))
    err = target - self.apply_angle
    if (v_ego < CITY_STRAIGHT_MAX_V and abs(float(measured_deg)) < CITY_STRAIGHT_MAX_ANGLE_DEG
        and abs(target) < CITY_STRAIGHT_MAX_ANGLE_DEG):
      accel_max *= float(np.interp(abs(err), CITY_STRAIGHT_ERR_BP, CITY_STRAIGHT_ACCEL_SCALE))
    # exact discrete braking curve: the fastest rate from which the trajectory can still stop at the target with
    # accel_max per frame (the continuous sqrt(2*A*e) overshoots by a frame)
    ad = accel_max * DT_CTRL
    brake = ad * (((0.25 + 2.0 * abs(err) / (ad * DT_CTRL)) ** 0.5) - 0.5) if ad > 0 else 0.0
    rate_des = float(np.sign(err)) * min(rate_max, brake, abs(err) / DT_CTRL)
    self.apply_rate += float(np.clip(rate_des - self.apply_rate, -accel_max * DT_CTRL, accel_max * DT_CTRL))
    # rate_max shapes rate_des only, so a wheel already turning faster at engage eases down at accel_max instead of being
    # stopped in one frame; the EPS's own per-frame jump limit stays a hard bound
    step_rate = step / DT_CTRL
    self.apply_rate = float(np.clip(self.apply_rate, -step_rate, step_rate))
    self.apply_angle += self.apply_rate * DT_CTRL
    # effort fade: the EPS loop pushes in proportion to (target - wheel), so sending wheel + w * (trajectory - wheel)
    # scales its effort by w. w eases 0 -> 1 (smoothstep) over engage_s after the request rises, so the loop takes the
    # wheel over gently instead of pulling it onto the trajectory at full stiffness. The sent angle still moves at most
    # the EPS's per-frame jump limit.
    out = self.apply_angle
    if effort_fade and engage_s > 0.0:
      x = min(1.0, (self.active_frames + 1) * DT_CTRL / engage_s)
      w = x * x * (3.0 - 2.0 * x)
      out = float(measured_deg) + w * (self.apply_angle - float(measured_deg))
    if effort_scale < 1.0:   # pre_yield_effort: the same effort scaling, as the driver's torque nears the press threshold
      out = float(measured_deg) + max(0.0, effort_scale) * (out - float(measured_deg))
    if not self.sent_active:
      self.out_angle = float(measured_deg)   # panda: the first target within one step of the measured angle
    std_lim = std_angle_limit(v_ego, self.linear, self.profile)
    self.out_angle = float(np.clip(self.out_angle + np.clip(out - self.out_angle, -step, step), -std_lim, std_lim))
    self.active_frames += 1
    self.sent_active = True
    return angle_to_raw(self.out_angle), True, ANGLE_PAYLOAD


def _follow_step(sender, v_ego: float) -> float:
  return min(float(np.interp(v_ego, _V, ANGLE_STEP_DEG)), std_angle_step(v_ego, sender.linear, sender.profile))


def sender_follow(sender: "AngleModeSender", measured_deg: float, measured_rate_deg_s: float, v_ego: float) -> int:
  """Protocol v3 YIELD (meps/protocol.py): while the driver overrides, the loop has no authority and the sent target
  follows the wheel, step-limited (the EPS jump limit and panda's step). The trajectory restarts from the wheel with the
  engage fade, so on the release the target walks from the wheel to the plan over Override Fade Up (smoothstep effort
  fade) instead of the v2 authority ramp: rwd-xray clarity/CLARITY_ANGLE_MODE_20261117/hand/V3_ANGLE_RAMP_20261124.md."""
  sender.apply_angle, sender.apply_rate, sender.active_frames = float(measured_deg), float(measured_rate_deg_s), 0
  step = _follow_step(sender, v_ego)
  sender.out_angle += float(np.clip(float(measured_deg) - sender.out_angle, -step, step))
  sender.sent_active = True
  return angle_to_raw(sender.out_angle)


class AuthorityRamp:
  """The angle loop's authority g (0..1) -> CUT = round(15 (1 - g)); byte 3 carries AUTH = 15 - CUT (byte3_v2). The EPS
  slews its own gain toward AUTH (up 3 and down 127 per tick on 0x0B) and zeroes it whenever the loop (re)activates."""
  def __init__(self):
    self.g = 0.0

  def update(self, active: bool, yielding: bool, fade_up_s: float) -> int:
    if not active:
      self.g = 0.0
    elif yielding:
      self.g = AUTH_MIN               # instant (route 000000ed: the 17-frame HKG fade pulled the wheel under the driver's hands)
    else:
      self.g = 1.0 if fade_up_s <= 0.0 else min(1.0, self.g + DT_CTRL / fade_up_s)
    return int(round(15.0 * (1.0 - self.g)))
