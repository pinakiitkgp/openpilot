"""Steering-wheel-button coast (Force coast, Pulse and glide) for the OP ("upstream") planner.

The StarPilot plannerd (selfdrive/controls/plannerd.py) owns the wheel-press coast: wheelAction slcCruiseEvent messages go
through CoastRuntime.receive (WheelConsumer admission, SafeMode, long-active authority, toggles), and its planner turns the
saved state into a CoastPlan with CoastRuntime.sample: a speed ceiling (Pulse and glide), forceDecel (Force coast) and a
brake floor. The OP plannerd had no owner for these events, so nothing consumed them.

This module hosts the same CoastRuntime for the OP plannerd, unchanged (starpilot/controllers/coast.py and wheel_actions.py
are shared, not copied): the same admission, the same toggles, the same plan. LongitudinalPlanner.update(wheel_coast=) applies
the plan to the OP planner's cruise target: ceiling -> min(v_cruise), force_decel -> v_cruise 0, brake_floor -> the cruise
acceleration floor. Parts of the StarPilot planner's use of the plan that have no OP counterpart (curve, navigation, Set
Speed Assist and Conditional gating) are not hosted.

Switch: the same saved wheel-button mapping and SafeMode checks the StarPilot planner honors; they sit inside
CoastRuntime.receive. create() returns None, and plannerd stays exactly as before, unless the car has openpilot longitudinal
control, is a wheel-button eligible car, and the planner is not the ICBM stock-ACC one (stock ACC must never be coasted).
Traffic mode (wheel action 6) has no OP owner: its toggles are discarded.

wheel_override_blocked (SLC): the StarPilot plannerd computes it from the Enhanced Stop and Curve owners only; the wheel coast
owner contributes nothing to it. The OP plannerd's SLC step therefore keeps passing False (its default).

Events: this port opens no socket. plannerd's one nonconflated slcCruiseEvent receive (the stream SLC and Conditional mode
already read) hands each valid wheelAction event to offer(), so every press reaches CoastRuntime exactly once.
"""

from collections import deque

from openpilot.starpilot.controllers.coast import CoastRuntime
from openpilot.starpilot.controllers.wheel_actions import eligible

EXTRA_SERVICES = ('deviceState',)  # the wheel consumer keys on the drive id and checks its freshness


class WheelCoastPort:
  def __init__(self, params, cp):
    self.params = params
    self.cp = cp
    self.runtime = CoastRuntime()
    self.pending = deque(maxlen=32)
    self.drive_start_ns = 0

  def services(self) -> list[str]:
    return list(EXTRA_SERVICES)

  def offer(self, event) -> None:
    """A valid wheelAction slcCruiseEvent message from plannerd's cruise-event receive."""
    self.pending.append(event)

  def sample(self, sm, now_ns: int, drive_id: int = 0):
    """One model frame: (CoastRuntime, params) for LongitudinalPlanner.update(wheel_coast=)."""
    if drive_id > 0 and self.drive_start_ns > 0 and drive_id != self.drive_start_ns:
      self.pending.clear()
    if drive_id > 0:
      self.drive_start_ns = drive_id
    waiting = deque(maxlen=32)
    while self.pending:
      event = self.pending.popleft()
      wire = event.slcCruiseEvent.wheelAction
      # a press that names a carState/carControl newer than the one this frame holds waits for it, until it expires
      if (int(wire.sourceCarStateMonoTime) > int(sm.logMonoTime['carState']) or
          int(wire.sourceCarControlMonoTime) > int(sm.logMonoTime['carControl'])) and now_ns <= int(wire.validUntilMonoTime):
        waiting.append(event)
      else:
        self.runtime.receive(event, self.params, self.cp, sm, now_ns=now_ns)
    self.pending = waiting
    self.runtime.traffic_toggles = 0  # Traffic mode is not hosted on the OP planner
    return self.runtime, self.params


def create(params, cp, *, icbm: bool = False) -> WheelCoastPort | None:
  """None unless this is an openpilot-longitudinal, wheel-button eligible car on the real (not ICBM) OP planner."""
  if icbm or not cp.openpilotLongitudinalControl or not eligible(cp):
    return None
  return WheelCoastPort(params, cp)
