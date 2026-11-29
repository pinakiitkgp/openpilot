"""Protocol v3 on the openpilot side (meps/protocol.py; spec rwd-xray lab/PROTOCOL_V3_20261125.md): a build in V3_BUILDS
(0x0E) gets angle frames marked in byte 2 (bits 3:2 = 3, request bit 0, bit 6 DRIVE / YIELD), byte 3 0, and STANDBY
(0x0D, target 0) while not steering. Builds 0x0B-0x0D keep the v2 frames."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from opendbc.car.honda.meps import protocol as P
from opendbc.car.honda.modified_eps import DEFAULT_SETTINGS
from opendbc.car.honda.tests import test_clarity_angle_mode as T
from opendbc.car.honda.tests.test_eps_cal_status import v4
from opendbc.car.honda.tests.test_meps_v2 import angle_on, start
from opendbc.car.honda.tests.test_sh2a_angle_mode import Car, make
from opendbc.car.honda.values import CAR

assert angle_on


def start_v3(**kw):
  from opendbc.car.honda.tests.test_linear_angle import lin_frame
  ci, f = start([v4(build=0x0E, steering=True, counter=k % 4) for k in range(8)], **kw)
  for k in range(4):
    ci.update([(f.t + (k + 1) * 10_000_000, [(0x6A2, lin_frame(0.0, 0.0, k), 0)])])
  assert ci.CS.linear_angle.steer_ok and ci.CS.eps_cal_status.protocol == 3
  return ci, f


def target(fr):
  return int.from_bytes(fr[0:2], "big", signed=True)


def test_codec():
  assert P.v3_byte2(True) == 0x4C and P.v3_byte2(False) == 0x0C and P.V3_STANDBY == 0x0D
  assert P.is_v3_angle(0x4C) and P.is_v3_angle(0x0C)
  assert not any(P.is_v3_angle(b) for b in (0x0D, 0x4D, 0x8C, 0xCC, 0x1C, 0x2C, 0x0E, 0x08, 0x48, 0xC8, 0x00))
  assert P.protocol_of(0x0E) == 3 and P.protocol_of(0x0D) == 2 and P.protocol_of(0x0F) is None
  assert 0x0E in P.LINEAR_ANGLE_BUILDS and 0x0E in P.KNOWN_BUILDS


def test_v3_idle_is_standby():
  ci, _ = start_v3()
  _, idle = T.e4(ci, False, 0.0, 0.0, v=20.0)
  assert idle[0:2] == bytes(2) and idle[2] == P.V3_STANDBY and idle[3] == 0


def test_v3_engage_drive_frames():
  ci, _ = start_v3()
  eng = [T.e4(ci, True, 5.0, 0.0, v=20.0)[1] for _ in range(200)]
  assert all(f[2] == 0x4C and f[3] == 0 for f in eng)                    # DRIVE marker, request 0, byte 3 0, every frame
  tg = [target(f) for f in eng]
  assert abs(tg[0]) <= 2 and tg[-1] == -50                             # from the wheel to the plan (raw = -10 x deg)


def test_v3_press_yields_and_follows_the_wheel_then_resumes_with_the_fade():
  ci, _ = start_v3()
  for _ in range(200):
    T.e4(ci, True, 5.0, 0.0, v=20.0)
  press = [T.e4(ci, True, 5.0, -8.0, v=20.0, pressed=True)[1] for _ in range(80)]
  assert all(f[2] == 0x0C and f[3] == 0 for f in press)                  # YIELD marker
  assert target(press[-1]) == 80                                         # the sent target reached the wheel (-8 deg)
  steps = [abs(target(b) - target(a)) for a, b in zip(press, press[1:], strict=False)]
  assert max(steps) <= 20                                                # step-limited (EPS jump limit / panda step at 20 m/s)
  rel = [T.e4(ci, True, 5.0, -8.0, v=20.0)[1] for _ in range(300)]
  assert all(f[2] == 0x4C for f in rel)                                  # DRIVE again at once
  tr = [target(f) for f in rel]
  assert abs(tr[0] - 80) <= 2                                            # resumes from the wheel, no jump
  assert tr[-1] == -50                                                   # and walks to the plan (effort fade)
  assert abs(tr[10] - 80) < abs(tr[60] - 80)                             # gently first


def test_v3_hold_off_drops_to_standby_during_a_press():
  ci, _ = start_v3(angle_hold_override=False)
  for _ in range(100):
    T.e4(ci, True, 5.0, 0.0, v=20.0)
  fr = [T.e4(ci, True, 5.0, -8.0, v=20.0, pressed=True)[1] for _ in range(80)][-1]
  assert fr[2] == P.V3_STANDBY and fr[0:2] == bytes(2)


class CrvV3(Car):
  driver_torque = 0
  send_torque = True

  def frames(self):
    frames = super().frames()
    if self.send_torque:
      frames.append(self.packer.make_can_msg("STEER_STATUS", self.bus.pt,
                                             {"STEER_TORQUE_SENSOR": self.driver_torque, "COUNTER": self.k % 4}))
    return frames


@pytest.mark.parametrize("hold", [True, False])
def test_v3_crv_waits_for_quiet_torque_and_rack_before_resuming(hold):
  ci = make(CAR.HONDA_CRV_5G, "TLA", "A220")
  ci.CC.modified_eps_settings = SimpleNamespace(current=lambda: replace(DEFAULT_SETTINGS, angle_hold_override=hold))
  car = CrvV3(ci, build=0x0E)
  held_marker = P.v3_byte2(False) if hold else P.V3_STANDBY

  def step(marker):
    cs, dat, accepted, _ = car.step(True, 0.)
    assert accepted
    assert dat[2] == marker
    return cs, dat

  for _ in range(12):
    car.step(True, 0.)
  step(P.v3_byte2(True))
  car.driver_torque = 2300
  assert step(held_marker)[0].steeringPressed

  # The torque-only driver flag clears after 100 ms. The rack is still moving at 50 deg/s.
  car.driver_torque = 100
  for i in range(28):
    car.wheel += 0.5
    cs, _ = step(held_marker)
    assert cs.steeringPressed == (i < 9)

  # Wait for the trailing rack rate to settle. The first qualifying frame starts the 350 ms timer.
  for _ in range(9):
    step(held_marker)
    if abs(ci.CS.linear_angle.rate_deg_s) < 25:
      break
  assert abs(ci.CS.linear_angle.rate_deg_s) < 25
  for _ in range(33):
    step(held_marker)

  # A renewed correction above the release threshold resets the dwell even below the original press threshold.
  car.driver_torque = 900
  assert not step(held_marker)[0].steeringPressed
  car.driver_torque = 100
  for _ in range(34):
    step(held_marker)
  _, resumed = step(P.v3_byte2(True))
  assert -target(resumed) / 10 == pytest.approx(car.wheel, abs=0.15)

  car.driver_torque = 2300
  assert step(held_marker)[0].steeringPressed


def test_v3_crv_stale_release_inputs_restart_the_dwell():
  ci = make(CAR.HONDA_CRV_5G, "TLA", "A220")
  car = CrvV3(ci, build=0x0E)
  for _ in range(12):
    car.step(True, 0.)
  car.driver_torque = 2300
  car.step(True, 0.)
  car.driver_torque = 0
  for _ in range(8):
    car.step(True, 0.)
  car.send_lin = False
  car.send_torque = False
  for _ in range(5):
    _, dat, accepted, _ = car.step(True, 0.)
    assert accepted and dat[2] != P.v3_byte2(True)
  assert dat[2] == P.V3_STANDBY
  assert ci.CS.linear_angle.rate_deg_s is None

  car.send_lin = True
  car.send_torque = True
  for _ in range(42):
    _, dat, accepted, _ = car.step(True, 0.)
    assert accepted and dat[2] == P.v3_byte2(False)
  _, dat, accepted, _ = car.step(True, 0.)
  assert accepted and dat[2] == P.v3_byte2(True)


def test_v3_frames_never_carry_the_request_or_byte3():
  ci, _ = start_v3()
  frames = [T.e4(ci, False, 0.0, 0.0)[1]] + [T.e4(ci, True, 5.0, 0.0)[1] for _ in range(50)] + \
           [T.e4(ci, True, 5.0, -3.0, pressed=True)[1] for _ in range(20)]
  for f in frames:
    assert not f[2] & 0x80 and f[3] == 0 and f[2] & 0x0C == 0x0C
    assert P.is_v3_angle(f[2]) or (f[2] == P.V3_STANDBY and f[0:2] == bytes(2))


@pytest.mark.parametrize("build", (0x0B, 0x0C, 0x0D))
def test_v2_builds_keep_v2_frames(build):
  ci, _ = start([v4(build=build, steering=True, counter=k % 4) for k in range(8)])
  assert ci.CS.eps_cal_status.protocol == 2
  _, idle = T.e4(ci, False, 0.0, 0.0)
  assert idle[3] == 0xF1 and idle[2] == 0


@pytest.mark.parametrize("dbc", ("acura_rdx_2020_can_generated", "honda_civic_hatchback_ex_2017_can_generated",
                                 "honda_clarity_hybrid_2018_can_generated"))
def test_v3_packer_byte2_on_bosch_and_nidec(dbc):
  from opendbc.can import CANPacker
  from opendbc.car.honda import hondacan
  can = type("C", (), {"lkas": 0})()
  pk = CANPacker(dbc)
  for b2, tg in ((0x4C, -1234), (0x0C, 4321), (0x0D, 0)):
    _, dat, _ = hondacan.create_steering_control(pk, can, tg, True, False, eps_mode=0xF1, angle_payload=0x20, arm_bits=0x48,
                                                 v3_byte2=b2)
    assert dat[2] == b2 and dat[3] == 0 and int.from_bytes(dat[0:2], "big", signed=True) == tg


def test_v3_low_torque_timeout_prevents_curve_unwind_latch():
  from opendbc.car.honda.modified_eps import (
    ANGLE_V3_RELEASE_FRACTION, ANGLE_V3_RELEASE_HOLD_S, ANGLE_V3_RELEASE_MAX_LOW_TORQUE_WAIT_S,
    SteeringPressedHysteresis,
  )
  h = SteeringPressedHysteresis(ANGLE_V3_RELEASE_HOLD_S, ANGLE_V3_RELEASE_FRACTION, ANGLE_V3_RELEASE_MAX_LOW_TORQUE_WAIT_S)
  assert h.update(2200.0, 2000.0, release_allowed=True, rate_allowed=False)
  # Even while rack rate stays above threshold (e.g. caster unwind in a curve), sustained low torque releases after timeout + hold.
  released = False
  for _ in range(100):
    if not h.update(0.0, 2000.0, release_allowed=True, rate_allowed=False):
      released = True
      break
  assert released
