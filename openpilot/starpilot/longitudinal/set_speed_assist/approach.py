"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ported from zoompilot (e2e_set_speed, commits e6baf0b50 and 2e9506a87) with the changes listed in NOTICE.md.
This software is licensed under a custom license requiring permission for use.
This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.

Set Speed Assist's approach pace: how hard the lift may pull toward the target speed, by speed and
personality. Its own module so the UI can read the ceiling without importing the controller.
"""
import math

import numpy as np

from openpilot.cereal import log

# Maximum acceleration by speed. Brisk initial take-off, then taper gradually toward set speed and highway pace.
APPROACH_BP = [0., 4., 9., 14., 18., 25.]  # m/s
APPROACH_V = [1.30, 1.45, 1.30, 1.05, 0.85, 0.65]  # m/s^2
# The square-root pace eases off at a steady jerk. The linear taper reduces it further
# within about 1.4 m/s of the target so the last few mph come in more gradually.
APPROACH_JERK = 0.065  # m/s^3
NEAR_TARGET_GAIN = 0.30  # 1/s
# The ceiling is Standard; the others move it by sunnypilot's accel boost step as of #2089.
APPROACH_PERSONALITY_OFFSET = {
  log.LongitudinalPersonality.relaxed: -0.15,
  log.LongitudinalPersonality.standard: 0.,
  log.LongitudinalPersonality.aggressive: 0.15,
}  # m/s^2


def approach_ceiling(v_ego: float, personality: int) -> float:
  """The most the floor asks for at v_ego, a long way under the target. personality: the enum's raw
  value (a capnp enum read from a message compares equal to it but hashes differently)."""
  return float(np.interp(v_ego, APPROACH_BP, APPROACH_V) + APPROACH_PERSONALITY_OFFSET[personality])


def approach_accel(v_ego: float, v_target: float, personality: int, *, pace_increase: float = 0.) -> float:
  """Acceleration ceiling while closing on the target. Retain the overspeed response."""
  gap = v_target - v_ego
  if gap <= 0.:
    return gap
  return min(math.sqrt(2. * APPROACH_JERK * gap), NEAR_TARGET_GAIN * gap, approach_ceiling(v_ego, personality) + pace_increase)
