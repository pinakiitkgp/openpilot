"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ported from zoompilot (e2e_set_speed, commits e6baf0b50 and 2e9506a87) with the changes listed in NOTICE.md.
This software is licensed under a custom license requiring permission for use.
This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.

Set Speed Assist for experimental mode.

The driving model has no set-speed input and keeps its own following distance. With no lead it
cruises at its own pace, a median 5.5 mph under the set speed in our experimental-mode logs; behind
a lead it followed a median 57 m further back than long_mpc's gap on aggressive. The planner's
min() keeps the car at the model's pace either way.

This lifts the e2e candidate toward what chill mode would do and never lowers it:

  e2e = a_model + lift,  lift -> authority * max(0, floor - a_model),  authority -> gain * fade

floor is chill mode's answer, the lower of the planner's own lead MPC and cruise candidates
(upstream's cruise law with SCC and SLA's targets), so with nothing to slow for experimental mode
drives and follows as chill does, closing on the target speed no harder than a production ACC
(approach.py, a step gentler on Relaxed and firmer on Aggressive). gain fades the lift out as
the model eases off, now or over its plan (a stop, a light, a closing lead), and below walking
pace, and fade as the road bends, now or ahead, at the current speed. The authority moves on a jerk
budget, except to let go for the model (REENGAGE_JERK). Every slowdown is the
model's: the lift only lets go of it, and a lead that brakes binds through the MPC candidate at
once.

A lift that could go negative made the car pump on a straight road: the plan's far end flickers
by several mph from one frame to the next, and handing back added speed on each flicker
alternated throttle and brake every 15-20 s. The lift reads the plan's speeds only for a slowdown
well past that flicker, and only to let go, so it has no such input to chase. Design and data: zoompilot's
docs/zoompilot/e2e-set-speed.md.
"""
import math
from enum import IntEnum

import numpy as np

from opendbc.car import rate_limit
from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import lead_slowing
from openpilot.selfdrive.modeld.constants import ModelConstants

LaneChangeState = log.LaneChangeState

PARAM = "SetSpeedAssist"
# How often the controller re-reads PARAM (zoompilot: 3 s).
PARAMS_UPDATE_PERIOD = 1.0  # s


class Inhibit(IntEnum):
  """Why the lift is not on (zoompilot's LongitudinalPlanZP.E2ESetSpeed.Inhibit, without the cereal struct)."""
  none = 0
  disabled = 1
  inactive = 2
  laneChange = 3
  invalid = 4


# The cruise candidate's jerk limit table: zoompilot's smart_cruise_control/limits.py _OP_LONG_J_BP/_VALS,
# equal to J_CRUISE_VALS in selfdrive/controls/lib/longitudinal_planner.py.
_OP_LONG_J_BP = [0., 10., 25., 40.]
_OP_LONG_J_VALS = [1.6, 1.2, 0.8, 0.6]


def op_long_cruise_jerk(v_ego: float) -> float:
  """The cruise candidate's jerk limit at this speed."""
  return float(np.interp(v_ego, _OP_LONG_J_BP, _OP_LONG_J_VALS))

# The lift fades in above walking pace: stop-and-go stays the model's.
MIN_SPEED = 5.0  # m/s
FULL_SPEED = 8.0  # m/s

# The model's acceleration wanders +-0.15 m/s^2 below 0.3 Hz in cruise and settles near -0.05..-0.1
# at the set speed, where it pushes back toward its own pace; the gain ramps below both.
GAIN_BP = [-0.3, -0.1]  # m/s^2
# No lift where the road ahead bends harder than this at the current speed.
FADE_LAT_BP = [0.6, 1.0]  # m/s^2
HORIZON = 10.0  # s
# Continuous physics curve fade (Option 2 — L4 comfort envelope + signed kinematic headroom):
# Comfort speed v_comf(kappa) solves (kappa * v^2 / A0)^4 + (kappa * v / W0)^4 = 1.
# Signed headroom a_kin = (v_comf^2 - v_ego^2) / denom; fade = 0 at a_kin <= 0, 1 at a_kin >= 0.8 m/s^2.
CURVE_COMF_LAT_ACCEL = 2.60     # m/s^2 asymptotic highway geometric lateral comfort ceiling
CURVE_COMF_YAW_RATE = 0.080     # rad/s (~4.6 deg/s) low/mid-speed yaw-rate comfort ceiling
CURVE_HEADROOM_TAU = 2.0        # s speed-invariant reaction / speed-shedding horizon (d_0 = max(v * tau, 5 m))
CURVE_HEADROOM_D_MIN = 5.0      # m minimum regularization distance near low speeds
CURVE_HEADROOM_BP = [0.0, 0.8]  # m/s^2 signed acceleration headroom -> fade [0, 1]
# The planned slowdown, read through GAIN_BP as its mean over HORIZON: the plan ending 1-3 m/s under
# the current speed (its far end flickers by about 1 m/s on a straight road), or a lead closing this
# fast. A lead counts in full under 15 s to contact and not at all past 25 s.
LEAD_TTC_BP = [15., 25.]  # s

# The lift rises at upstream's cruise jerk, as the cruise candidate it stands in for. This is the
# slowest it eases off, e.g. on a lane change or a bend.
LIFT_FALL = 2.4  # m/s^3

# With k = gain * fade, e2e = a_model + k * gap = (1 - k) * a_model + k * floor (gap = floor - a_model):
# a blend of two smooth signals, plus k' * gap. That term is all the jerk the lift adds, and k is read
# each frame from flickering inputs (the path's bends over 10 s, the model's wander), so k moves on a
# jerk budget: it re-engages at most REENGAGE_JERK / gap a second, and the fade, a comfort gate (curve
# speed is SCC's, through the floor), moves at most FADE_JERK / gap either way. Letting go for the
# model (the gain, a lane change) is still at once. docs/zoompilot/e2e-set-speed.md, "Authority".
REENGAGE_JERK = 0.3  # m/s^3
FADE_JERK = 0.3  # m/s^3
MIN_GAP = 0.05  # m/s^2, only to bound the step at a closed gap

# Lead gate (owner, 2026-11-20; replay only, not driven): the same rule as Accel Boost's lead gate
# (selfdrive/controls/lib/accel_boost.py lead_slowing: a lead within 4 s headway closing faster than
# 0.5 m/s or braking harder than 0.5 m/s^2), so no lift toward a lead the car is catching or that is
# slowing. Replay of f9 (a9d3ed8ef1): without it the lift was on in 817 such rows, up to +0.6 over the
# model, while the TTC gate (LEAD_TTC_BP) saw ~50 s. The authority fades out over LEAD_GATE_FADE_OUT_S
# and back in over LEAD_GATE_FADE_IN_S, as Accel Boost's does. The planner passes its AccelBoost's
# lead_gate (Bosch-A Honda), so other cars keep the ported behavior.
LEAD_GATE_FADE_OUT_S = 0.5
LEAD_GATE_FADE_IN_S = 2.0

T_IDXS = np.asarray(ModelConstants.T_IDXS)
HORIZON_MASK = T_IDXS <= HORIZON


def curve_comfort_speed(kappa, a0: float = CURVE_COMF_LAT_ACCEL, w0: float = CURVE_COMF_YAW_RATE):
  """Comfort speed v_comf(kappa) solving (kappa * v^2 / a0)^4 + (kappa * v / w0)^4 = 1."""
  k = np.maximum(np.abs(kappa), 1e-6)
  k2 = k * k
  term = k2 / (w0 ** 4)
  u = 2.0 / (k2 * (term + np.sqrt(term * term + 4.0 / (a0 ** 4))))
  return u ** 0.25


def _median3(arr: np.ndarray) -> np.ndarray:
  """3-point edge-padded spatial median along the path to reject single-sample vision spikes."""
  pad = np.pad(arr, (1, 1), mode='edge')
  return np.median(np.stack((pad[:-2], pad[1:-1], pad[2:]), axis=0), axis=0)


def kinematic_curve_fade(v_ego: float, kappa_path: np.ndarray, pos_x: np.ndarray, kappa_now: float) -> float:
  """Continuous speed-band-free curve fade from signed kinematic headroom to v_comf(kappa)."""
  ks = _median3(np.abs(kappa_path))
  vc_path = curve_comfort_speed(ks)
  vc_now = float(curve_comfort_speed(abs(kappa_now)))
  d_reg = max(v_ego * CURVE_HEADROOM_TAU, CURVE_HEADROOM_D_MIN)
  dv2 = vc_path * vc_path - v_ego * v_ego
  # Negative dv2 (must slow before curve ahead): divide by 2*(x + d_reg) (true braking kinematics).
  # Non-negative dv2 (comfortable headroom): divide by 2*d_reg so distant gentle curves never falsely shrink headroom.
  denom = np.where(dv2 < 0., 2. * (np.maximum(pos_x, 0.) + d_reg), 2. * d_reg)
  a_kin_path = dv2 / denom
  a_kin_now = (vc_now * vc_now - v_ego * v_ego) / (2. * d_reg)
  a_kin = min(float(np.min(a_kin_path)), a_kin_now)
  return float(np.interp(a_kin, CURVE_HEADROOM_BP, [0., 1.]))


def planned_slowdown(v_ego: float, plan_v: np.ndarray, lead) -> float:
  """m/s the car is set to shed over the horizon: down to the plan's lowest speed, or a closing
  lead's closing speed as it nears contact."""
  drop = v_ego - float(np.min(plan_v[HORIZON_MASK]))
  if lead.present and math.isfinite(lead.vRel) and math.isfinite(lead.dRel) and lead.vRel < 0.:
    ttc = max(lead.dRel, 0.) / -lead.vRel
    drop = max(drop, -lead.vRel * float(np.interp(ttc, LEAD_TTC_BP, [1., 0.])))
  return drop


class SetSpeedAssistController:
  def __init__(self, params=None, dt: float = DT_MDL):
    self.params = params  # made on the first read when not given: a missing params store reads as off
    self.dt = dt
    self.params_frames = max(1, int(PARAMS_UPDATE_PERIOD / dt))
    self.frame = -1
    self._polled = False
    self.enabled = False
    self.reengage_jerk = REENGAGE_JERK
    self.fade_jerk = FADE_JERK
    self._reset(Inhibit.disabled)

  def _reset(self, reason) -> None:
    self.gain = 0.
    self.fade = 0.
    self.plan_fade = 0.
    self.floor = 0.
    self.authority = 0.
    self.lift = 0.
    self.lead_scale = 1.
    self.inhibit = reason
    self._fresh = True  # the fade starts from the road as it is, with nothing to smooth yet

  def _update_params(self) -> None:
    if self.frame % self.params_frames == 0:
      self.enabled = self._read_enabled()

  def _read_enabled(self) -> bool:
    """The setting, off when unset, unreadable or unknown to a params library built before the key existed."""
    try:
      if self.params is None:
        self.params = Params()
      return bool(self.params.get_bool(PARAM))
    except Exception:
      return False

  def poll(self) -> bool:
    """Advance one frame and re-read the setting when due. Returns whether the assist is in control:
    on, or switched off with a lift still easing out. The planner hook calls this before choosing
    between this controller and Accel Boost; the next update() then uses the same frame."""
    self.frame += 1
    self._update_params()
    self._polled = True
    return self.engaged

  @property
  def engaged(self) -> bool:
    return self.enabled or self.lift != 0.

  def update(self, sm, a_model: float, a_chill: float, is_e2e: bool, reset_state: bool,
             steer_lat_accel: float = 0., lead_gate: bool = False, highway_curve_fade: bool = False) -> float:
    """Return the e2e candidate; a_model unchanged whenever the feature is off or idle.
    a_chill: the floor, the lower of the planner's lead MPC and cruise candidates and the approach pace.
    steer_lat_accel: lateral acceleration from the measured steering angle.
    lead_gate: fade the lift out toward a closing or braking lead (Accel Boost's lead_slowing)."""
    if not self._polled:
      self.poll()
    self._polled = False

    # switched off with a lift on: it eases out below, then the controller idles
    if not self.enabled and self.lift == 0.:
      self._reset(Inhibit.disabled)
      return a_model
    if not is_e2e or reset_state:
      self._reset(Inhibit.inactive)
      return a_model

    md = sm['modelV2']
    v_ego = sm['carState'].vEgo
    vel = np.asarray(md.velocity.x, dtype=float)
    yaw_rate = np.asarray(md.orientationRate.z, dtype=float)
    if (len(vel) != ModelConstants.IDX_N or len(yaw_rate) != ModelConstants.IDX_N or
        not (np.isfinite(vel).all() and np.isfinite(yaw_rate).all()) or
        not all(math.isfinite(x) for x in (v_ego, a_model, a_chill, steer_lat_accel))):
      self._reset(Inhibit.invalid)
      return a_model

    # the road's geometry at the current speed, not the plan's speeds, which flicker. The path
    # reads a sustained bend 10-20% low, so the measured one counts too
    if highway_curve_fade:
      kappa_path = (np.abs(yaw_rate) / np.maximum(vel, 1.))[HORIZON_MASK]
      pos_x = np.asarray(md.position.x, dtype=float)
      if len(pos_x) == ModelConstants.IDX_N and np.isfinite(pos_x).all():
        xs = pos_x[HORIZON_MASK]
      else:
        xs = np.maximum(vel[HORIZON_MASK], 0.) * T_IDXS[HORIZON_MASK]
      kappa_now = abs(steer_lat_accel) / max(v_ego * v_ego, 1.0)
      fade = kinematic_curve_fade(v_ego, kappa_path, xs, kappa_now)
    else:
      kappa_ahead = float(np.max((np.abs(yaw_rate) / np.maximum(vel, 1.))[HORIZON_MASK]))
      lat_ahead = max(abs(steer_lat_accel), kappa_ahead * v_ego ** 2)
      fade = float(np.interp(lat_ahead, FADE_LAT_BP, [1., 0.]))

    self.floor = a_chill
    # the model's decision, now and over its plan: a gentle coast toward a stop still lets go
    self.plan_fade = float(np.interp(-planned_slowdown(v_ego, vel, sm['radarState'].leadOne) / HORIZON, GAIN_BP, [0., 1.]))
    # stop-and-go stays the model's: the gain fades in above walking pace
    self.gain = (min(float(np.interp(a_model, GAIN_BP, [0., 1.])), self.plan_fade) *
                 float(np.interp(v_ego, [MIN_SPEED, FULL_SPEED], [0., 1.])))
    gap = max(0., self.floor - a_model)
    fade_step = self.fade_jerk * self.dt / max(gap, MIN_GAP)
    self.fade = fade if self._fresh else float(np.clip(fade, self.fade - fade_step, self.fade + fade_step))
    self._fresh = False

    if not self.enabled:
      self.inhibit = Inhibit.disabled
    elif md.meta.laneChangeState != LaneChangeState.off:
      self.inhibit = Inhibit.laneChange
    else:
      self.inhibit = Inhibit.none
    if lead_gate:
      if lead_slowing(sm, v_ego):
        self.lead_scale = max(0., self.lead_scale - self.dt / LEAD_GATE_FADE_OUT_S)
      else:
        self.lead_scale = min(1., self.lead_scale + self.dt / LEAD_GATE_FADE_IN_S)
    else:
      self.lead_scale = 1.
    authority = self.gain * self.fade * self.lead_scale if self.inhibit == Inhibit.none else 0.
    self.authority = min(authority, self.authority + self.reengage_jerk * self.dt / max(gap, MIN_GAP))
    target = self.authority * gap
    # Normally the lift eases off at LIFT_FALL. When the model starts to brake the gain drops, and
    # the lift may drop with it in one frame, so at gain 0 the model's braking is not delayed.
    fall = max(LIFT_FALL * self.dt, (1. - self.gain) * self.lift)
    self.lift = rate_limit(target, self.lift, -fall, op_long_cruise_jerk(v_ego) * self.dt)
    return a_model + self.lift
