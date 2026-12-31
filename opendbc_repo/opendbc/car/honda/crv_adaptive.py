"""Opt-in PBM gas calibration. Delay and operating regions adapted from Honda-ATM-Testing-pbm f182881d."""
import math
from collections import deque
from typing import NamedTuple

from opendbc.car import DT_CTRL, structs

TICK_NS = round(2 * DT_CTRL * 1e9)
# Effective gas-to-aEgo delay from the donor's six rolling CR-V recordings.
LAG_NS = 460_000_000
LAG_TICKS = round(LAG_NS / TICK_NS)
LIMITS = ((.65, 1.35), (.75, 1.35), (-.10, .10))  # gas slope, road load, offset (m/s²)
GAS, WIND, OFFSET = range(3)
MAX_RATES = (.10, .05, .05)  # per second
PID = structs.CarControl.Actuators.LongControlState.pid


class Sample(NamedTuple):
  time_ns: int
  accel: float
  pitch: float
  sensitivity: float


def clip(value, lo, hi):
  return max(lo, min(value, hi))


class CrvAdaptive:
  def __init__(self):
    self.factors = [1., 1., 0.]
    self.history: deque[Sample] = deque(maxlen=LAG_TICKS + 1)
    self.reset_window()

  def reset_window(self):
    self.history.clear()
    self.region = self.direction = None
    self.consistent_ns = self.strong_ns = 0

  def lookup(self, force, drag, floor, speed):
    # Keep zero gas anchored to each controller's existing coast threshold.
    # Fade in after crawl and bound the correction close to zero gas.
    if force <= floor or speed <= 3.:
      return force
    gas, wind, offset = self.factors
    lever = force - floor
    correction = clip(offset + (wind - 1.) * drag, -.5 * lever, .5 * lever)
    return force + min(1., (speed - 3.) / 2.) * ((gas - 1.) * lever + gas * correction)

  def observe(self, now_nanos, cc, cs, accel, force, drag, floor, gas, requested_gas, max_gas, braking):
    """Observe the final gas command after ramp and release limits. Only future lookups change."""
    if (now_nanos is None or now_nanos < 0 or not cc.enabled or not cc.longActive or cc.cruiseControl.override or
        cc.actuators.longControlState != PID or cs.gasPressed or cs.brakePressed or braking or
        cs.standstill or not cs.canValid or cs.canTimeout or cs.vEgo < 5. or
        len(cc.orientationNED) != 3 or not 0.5 < gas < max_gas - .5 or gas != requested_gas or
        not all(map(math.isfinite, (now_nanos, cs.vEgo, cs.aEgo, accel, force, drag, *cc.orientationNED)))):
      self.reset_window()
      return

    _, wind, offset = self.factors
    correction = offset + (wind - 1.) * drag
    margin = .5 * (force - floor)
    if margin <= 0.:
      self.reset_window()
      return

    lever = force - floor + clip(correction, -margin, margin)
    # Require the entire delay window to identify just one parameter.
    if accel > .20 and lever > .25:
      region, sensitivity = GAS, lever / 50.
    elif -.05 <= accel <= .15 and cs.vEgo >= 22. and force > 0. and drag > 0.:
      region, sensitivity = WIND, drag / 100.
    elif -.05 <= accel <= .10 and cs.vEgo < 22.:
      region, sensitivity = OFFSET, 1. / 400.
    else:
      self.reset_window()
      return

    if region != self.region or (self.history and not 0 < now_nanos - self.history[-1].time_ns <= 2 * TICK_NS):
      self.reset_window()
      self.region = region
    self.history.append(Sample(now_nanos, accel, cc.orientationNED[1], sensitivity))
    if len(self.history) <= LAG_TICKS:
      return

    past = self.history[0]
    accels = [s.accel for s in self.history]
    pitches = [s.pitch for s in self.history]
    error = past.accel - cs.aEgo
    if (abs(now_nanos - past.time_ns - LAG_NS) > 2 * TICK_NS or
        max(accels) - min(accels) > .15 or max(pitches) - min(pitches) > .01 or abs(error) <= .03):
      self.direction = None
      self.consistent_ns = self.strong_ns = 0
      return

    # At the near-coast limit only allow corrections back toward neutral.
    if region != GAS and ((error > 0 and correction >= margin) or (error < 0 and correction <= -margin)):
      self.reset_window()
      return

    dt = min(TICK_NS, now_nanos - self.history[-2].time_ns)
    if self.direction != (error > 0):
      self.direction = error > 0
      self.consistent_ns = self.strong_ns = 0
    self.consistent_ns += dt
    self.strong_ns = self.strong_ns + dt if abs(error) >= .08 else 0
    if self.consistent_ns < 260_000_000:
      return
    # Ramp up only after half a second of large same-sign residuals.
    gain = 1. + clip((self.strong_ns - 500_000_000) / 500_000_000, 0., 1.)
    rate = gain * clip(error, -.3, .3) * past.sensitivity * 1e9 / TICK_NS
    limit = MAX_RATES[region]
    step = clip(rate, -limit, limit) * dt / 1e9
    self.factors[region] = clip(self.factors[region] + step, *LIMITS[region])
