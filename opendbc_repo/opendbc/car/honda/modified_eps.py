"""Modified-EPS Honda steering in the car controller (from vfn), for every Honda on a recognized modified EPS.

Kept free of openpilot settings: openpilot attaches a source of ModifiedEpsSettings (starpilot/car/honda/modified_eps.py)
to the car controller and car state; without one the defaults below apply.

INVARIANT: every stage here may only reduce the command because the car genuinely cannot deliver it -- below the
minimum steer speed or cut for a driver override. controlsd turns any
difference between CC.actuators.torque and what is sent into steer_limited_by_safety, which freezes the lateral
integrator, so comfort shaping (the output low-pass) lives in the lateral controller, never here.
"""
from dataclasses import dataclass

import numpy as np

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.honda.values import HondaFlags, STEER_THRESHOLD

STOCK_STEER_THRESHOLD = 1200


@dataclass(frozen=True)
class ModifiedEpsSettings:
  override_threshold: int = 2000         # HondaDriverOverrideThreshold, driver torque for steeringPressed (stock 1200)
  min_steer_speed_mph: int = 1           # HondaMinSteerSpeed, no torque below this (0 = no speed gate)
  fade_down_s: float = 0.0               # HondaOverrideFadeDownSecs, soft cut on a press, request held while it eases out (0 = cut at once)
  fade_up_s: float = 1.25                # HondaOverrideFadeUpSecs: time to bring steering back after a press (angle hold: the authority climb)
  torque_scale: float = 0.0              # HondaOverrideTorqueScale / 100, torque kept while pressed
  assist_during_override: bool = False   # HondaDriverAssistDuringOverride, keep LKAS active while pressed
  angle_hold_override: bool = True       # HondaClarityAngleHoldOverride, Clarity angle mode: hold the request through an override (authority -> 0)
  angle_rate_limit_deg_s: float = 300.0  # HondaEpsAngleRateLimit, Clarity angle mode: cap on the target's rate in CarController (0 = off)


DEFAULT_SETTINGS = ModifiedEpsSettings()


def modified_eps(CP) -> bool:
  return (CP.brand == "honda" and bool(CP.flags & HondaFlags.EPS_MODIFIED) and
          not CP.passive and not CP.dashcamOnly and not CP.notCar)


def current_settings(source) -> ModifiedEpsSettings:
  return source.current() if source is not None else DEFAULT_SETTINGS


def steering_pressed_threshold(CP, override_threshold: int) -> float:
  # A modified EPS pushes column torque of its own, which trips the stock threshold. The setting is in stock-1200 units;
  # a car whose stock threshold differs scales it.
  stock = STEER_THRESHOLD.get(CP.carFingerprint, STOCK_STEER_THRESHOLD)
  if override_threshold <= 0:
    return stock
  return override_threshold if stock == STOCK_STEER_THRESHOLD else stock * override_threshold / STOCK_STEER_THRESHOLD


# Clarity angle mode: the press threshold follows the wheel angle. Driver Override Threshold is the value from
# ANGLE_THRESHOLD_BP[-1] up; toward center it scales down. Owner's 0x05 angle-mode drive 11-19 (route 000000ea, 15
# segments, lateral active, no press within 2 s): |torque| max 1193 / p99.9 991 at 0-5 deg, 591 at 5-15, 1218 at 15-45,
# but 1601 (p99.9 1585, 21 frames > 1300) at 45-90 deg; real presses peaked 1500-2700. So near center a press can count
# from ~1300 (with 1660: 1295 / 1394 / 1660) and large angles keep the full setting, where a false press would fade the
# angle loop out mid-turn. The top stays at the setting (not above): the stock EPS flags its own override at
# |T_comp| >= 1536 and a press openpilot sees later than the EPS risks the stock lockout (scale vs this torque unverified).
ANGLE_THRESHOLD_BP = [5., 15., 45.]       # |steering angle| deg
ANGLE_THRESHOLD_SCALE = [0.78, 0.84, 1.0]


def angle_mode_threshold(threshold: float, steering_angle_deg: float) -> float:
  return threshold * float(np.interp(abs(steering_angle_deg), ANGLE_THRESHOLD_BP, ANGLE_THRESHOLD_SCALE))


def lane_change_nudge_torque(CP) -> float | None:
  # With steeringPressed raised on a modified EPS, a lane-change nudge still counts at the car's stock threshold.
  return STEER_THRESHOLD.get(CP.carFingerprint, STOCK_STEER_THRESHOLD) if modified_eps(CP) else None


# A press starts over the threshold and ends once the torque has stayed under RELEASE_FRACTION of it for RELEASE_HOLD_S.
# With one level the press flickered: the cut takes away the torque the driver leans on, their reading drops under the
# line, the fade brings it back and they cross again (2026-11 logs, 7 cars: 58-79% of presses within 1.5 s of the last).
# The hold is 0.1 s: 0.3 s kept openpilot off ~0.3 s after the driver let go (Clarity 11-15: 0.29 s, then the 0.5 s
# fade), and on the CR-V A220's recorded torque 0.1 s cut the re-presses within 1.5 s as far as 0.15 s did.
# 11-24 (owner): release level lowered 0.6 -> 0.4 of the threshold. Drivers still steering through a turn let their
# torque sag below 60 % and op took back over mid-manoeuvre (stutter); the press now has to fall further before op resumes.
RELEASE_FRACTION = 0.4
RELEASE_HOLD_S = 0.1
# Honda v3 angle-mode override release (Safe B): deeper release fraction + 0.30 s hold bridges highway counter-steer
# zero crossings without lowering entry thresholds. Highway small-angle overrides use a tighter 10 deg/s rack-rate gate,
# while curves (>= 15 deg) keep 25 deg/s, and a 0.45 s low-torque timeout ensures caster unwind never traps openpilot off.
ANGLE_V3_RELEASE_FRACTION = 0.20
ANGLE_V3_RELEASE_HOLD_S = 0.35
ANGLE_V3_RELEASE_MAX_RACK_RATE_DEG_S = 25.0
ANGLE_V3_RELEASE_CITY_MAX_RACK_RATE_DEG_S = 15.0
ANGLE_V3_RELEASE_HW_SPEED_MS = 15.0
ANGLE_V3_RELEASE_HW_MAX_ANGLE_DEG = 15.0
ANGLE_V3_RELEASE_HW_MAX_RACK_RATE_DEG_S = 10.0
ANGLE_V3_RELEASE_MAX_LOW_TORQUE_WAIT_S = 0.50
# Curve safety (11-28 audit): a driver who lets go mid-curve leaves the wheel self-centering at 10-60 deg/s. The rack-rate
# gate read that as "still moving" and held YIELD for the 0.45 s timeout plus the 0.30 s hold: 0.74 s with no steering, the
# wheel unwinding 5.5 deg on a 6 deg highway curve and 22-44 deg in a city turn before openpilot took it back. A wheel
# moving toward center with the driver's torque gone is the car losing the curve, not the driver steering, so after
# ANGLE_V3_UNWIND_LOW_TORQUE_S of quiet torque the yield ends at once. The quiet time keeps Safe B's protection: a
# counter-steer torque zero crossing lasts 0.05-0.15 s (route 0000002f seg 18: one 100 ms qlog frame) and never gets here.
ANGLE_V3_UNWIND_LOW_TORQUE_S = 0.25
ANGLE_V3_UNWIND_MIN_ANGLE_DEG = 2.0       # below this the wheel is at center, nothing to lose
ANGLE_V3_UNWIND_MIN_RATE_DEG_S = 3.0      # slower than this is not a self-centering unwind
# Safe B's 0.30 s hold is for highway counter-steer zero crossings on the straight. In a curve (the car's measured lateral
# acceleration, yaw rate x speed, from ANGLE_V3_CURVE_LAT_ACCEL; or |wheel| >= 15 deg without a yaw sensor) the hold is
# the pre-Safe-B 0.15 s, so a driver who lets go is never without steering longer than that.
ANGLE_V3_CURVE_LAT_ACCEL = 1.0            # m/s^2
ANGLE_V3_CURVE_RELEASE_HOLD_S = 0.15


def angle_v3_unwinding(angle_deg: float | None, rate_deg_s: float | None) -> bool:
  """The wheel is returning toward center (self-aligning, or the driver feeding it back): moving, off center, and the
  rate's sign opposite the angle's. None (no fresh rack-linear samples) is never an unwind."""
  if angle_deg is None or rate_deg_s is None:
    return False
  return (abs(angle_deg) >= ANGLE_V3_UNWIND_MIN_ANGLE_DEG and abs(rate_deg_s) >= ANGLE_V3_UNWIND_MIN_RATE_DEG_S and
          angle_deg * rate_deg_s < 0.0)


class SteeringPressedHysteresis:
  def __init__(self, release_hold_s: float = RELEASE_HOLD_S, release_fraction: float = RELEASE_FRACTION,
               max_low_torque_wait_s: float | None = None):
    self.release_hold_s = release_hold_s
    self.release_fraction = release_fraction
    self.max_low_torque_wait_s = max_low_torque_wait_s
    self.pressed = False
    self.below_s = 0.0
    self.low_torque_s = 0.0

  def update(self, steering_torque: float, threshold: float, *, release_allowed: bool = True,
             rate_allowed: bool = True, unwinding: bool = False, release_hold_s: float | None = None) -> bool:
    hold_s = self.release_hold_s if release_hold_s is None else min(self.release_hold_s, release_hold_s)
    if not self.pressed:
      self.pressed = abs(steering_torque) > threshold
      self.below_s = 0.0
      self.low_torque_s = 0.0
    else:
      low_torque = release_allowed and abs(steering_torque) < self.release_fraction * threshold
      self.low_torque_s = self.low_torque_s + DT_CTRL if low_torque else 0.0
      timeout_ok = self.max_low_torque_wait_s is not None and self.low_torque_s >= self.max_low_torque_wait_s - 1e-6
      self.below_s = self.below_s + DT_CTRL if (low_torque and (rate_allowed or timeout_ok)) else 0.0
      self.pressed = self.below_s < hold_s - 1e-6
      if unwinding and self.low_torque_s >= min(ANGLE_V3_UNWIND_LOW_TORQUE_S, hold_s) - 1e-6:
        self.pressed = False   # hands off and the wheel self-centering: hand steering back now (curve safety)
    return self.pressed


def below_min_steer_speed(v_ego: float, min_steer_speed_mph: float) -> bool:
  """The Min Steer Speed gate. 0 turns it off: at standstill vEgo dithers around zero (-1e-5 .. 0), so `v < 0` would
  drop the request on every negative sample (Clarity joystick 11-24: request on/off every 0.3 s at a stop)."""
  return min_steer_speed_mph > 0 and v_ego < min_steer_speed_mph * CV.MPH_TO_MS


def get_eps_modified_steering_pressed(
  raw_pressed: bool, steering_torque: float, torque_cmd: float, filter_s: float, previous_pressed: bool
) -> tuple[float, bool]:
  # carstate's steeringPressed (SteeringPressedHysteresis) is the press. The 0.28 s hold this used to add on a press
  # along the command guarded the wrong side: the EPS's own column torque reads against its command 60-85% of the time.
  return 0.0, bool(raw_pressed)


class ModifiedEpsSteering:
  def __init__(self):
    self.steering_pressed_filter_s = 0.0
    self.steering_pressed_prev = False
    self.override_ramp = 1.0
    self.lat_active_prev = False
    self.last_torque = 0.0

  def update(self, CC, CS, settings: ModifiedEpsSettings) -> tuple[float, bool, bool]:
    """Returns (torque to send, LKAS active, filtered steering pressed)."""
    torque_cmd = float(CC.actuators.torque) if CC.latActive else 0.0
    steering_pressed = False
    releasing = False
    below_min_speed = below_min_steer_speed(CS.out.vEgo, settings.min_steer_speed_mph)
    if below_min_speed:
      torque_cmd = 0.0

    if CC.latActive:
      # The same press detector as the modified-EPS lateral controllers, so the actuator never fades on a press the
      # controller does not see (false safety limiting and integrator-freeze churn).
      self.steering_pressed_filter_s, steering_pressed = get_eps_modified_steering_pressed(
        bool(CS.out.steeringPressed), float(CS.out.steeringTorque), torque_cmd,
        self.steering_pressed_filter_s, self.steering_pressed_prev)
      self.steering_pressed_prev = steering_pressed

      if not self.lat_active_prev:
        self.override_ramp = 0.0
      if steering_pressed and settings.fade_down_s > 0.0:
        # Soft cut: ease the torque out with the LKAS request still on, then drop it. A step to 0 jerked the wheel
        # (2.6-49 deg in 0.3 s after a press), and the EPS already fades our torque itself as the driver's rises. The
        # request is not held for the whole press: with it on the firmware damps wheel rate (Clarity A030 Kp*(R5 - R6)),
        # which the driver would feel as drag. The limit also spreads the lateral controller's own steps, such as its
        # feedforward dropping out on the press.
        step = DT_CTRL / settings.fade_down_s
        self.override_ramp = max(settings.torque_scale, self.override_ramp - step)
        target = torque_cmd * self.override_ramp
        torque_cmd = rate_limit(target, self.last_torque, -step, step)
        releasing = self.override_ramp > settings.torque_scale or abs(torque_cmd - target) > 1e-4
      elif steering_pressed:
        self.override_ramp = settings.torque_scale
        torque_cmd *= self.override_ramp
      else:
        self.override_ramp = 1.0 if settings.fade_up_s <= 0.0 else min(1.0, self.override_ramp + DT_CTRL / settings.fade_up_s)
        torque_cmd *= self.override_ramp
    else:
      self.override_ramp = 0.0
      self.steering_pressed_filter_s = 0.0
      self.steering_pressed_prev = False

    # Unlike a low-pass filter, the limiter withholds authority for as long as it is saturated, so reporting it as
    # limiting -- and freezing the integrator against it -- is correct.

    self.last_torque = torque_cmd
    self.lat_active_prev = CC.latActive
    lkas_active = CC.latActive and (settings.assist_during_override or releasing or not steering_pressed) and not below_min_speed
    return torque_cmd, lkas_active, steering_pressed
