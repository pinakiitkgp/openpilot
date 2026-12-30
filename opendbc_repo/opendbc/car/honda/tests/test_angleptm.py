"""Simulated AnglePTM frames. These tests make no connection to a vehicle."""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.honda import hondacan
from opendbc.car.honda.fingerprints import FW_VERSIONS
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.meps.angle_profiles import CAR_ROWS
from opendbc.car.honda.meps.modified_eps import ModifiedEpsSettings
from opendbc.car.honda.meps.protocol import V3_DRIVE, V3_STANDBY
from opendbc.car.honda.values import CAR, HondaSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces


A220 = b"39990+TLA+A220\x00\x00"
EPS = 0x18da30f1


def interface(image=A220, enabled=True, car=CAR.HONDA_CRV_5G, address=EPS, long=False):
  fp = gen_empty_fingerprint()
  fw = [structs.CarParams.CarFw(ecu="eps", address=address, fwVersion=image)] if image else []
  cp = CarInterface.get_params(car, fp, fw, long, False, False)
  cp.carFw = fw
  sp = CarInterface.get_params_sp(cp, car, fp, fw, long, False, False)
  setup_interfaces(CarInterface, cp, sp, [{"HondaMepsAngleMode": enabled}])
  return CarInterface(cp, sp)


def packet(address, data, bus):
  return libsafety_py.make_CANPacket(address, bus, data)


class TestAnglePTM(unittest.TestCase):
  def setUp(self):
    self.ci = interface()
    self.pt = self.ci.can_parsers[Bus.pt]
    self.packer = CANPacker(self.pt.dbc_name)
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()
    self.configure(self.ci)
    self.ci.update([])
    self.now = 0

  def configure(self, ci):
    cfg = ci.CP.safetyConfigs[-1]
    self.assertEqual(self.safety.set_safety_hooks(cfg.safetyModel.raw, cfg.safetyParam), 0)

  def test_profile(self):
    cp = self.ci.CP
    self.assertEqual(cp.steerControlType, "angle")
    self.assertAlmostEqual(cp.steerRatio, 16.28, places=4)
    self.assertEqual(cp.safetyConfigs[-1].safetyParam, 0x3001)
    self.assertEqual(self.ci.CC.CAN.lkas, 0)
    self.assertEqual(interface(long=True).CC.CAN.lkas, 1)
    self.assertEqual(interface(long=True).CP.safetyConfigs[-1].safetyParam, 0x3003)
    for car in CAR_ROWS:
      images = FW_VERSIONS[car][(structs.CarParams.Ecu.eps, EPS, None)]
      for image in (img for img in images if b'+' in img):
        with self.subTest(car=car, image=image):
          ci = interface(image, car=car)
          self.assertFalse(ci.CP.dashcamOnly)
          self.assertEqual(ci.CP.steerControlType, "angle")
          self.assertIsNotNone(ci.CC.angle_sender)
          self.assertIn(0x6A2, ci.can_parsers[Bus.pt].addresses)
          self.configure(ci)
          self.assertTrue(self.safety.safety_tx_hook(packet(
            *hondacan.create_steering_control_v3(ci.CC.packer, ci.CC.CAN, 0, V3_STANDBY))))

  def test_identity(self):
    for ci in (interface(None), interface(enabled=False), interface(b"39990-TLA-A220\0\0")):
      self.assertEqual(ci.CP.steerControlType, "torque")
      self.assertIsNone(ci.CC.angle_sender)
      self.assertFalse(ci.CP.safetyConfigs[-1].safetyParam & HondaSafetyFlags.ANGLE)
      self.assertFalse(ci.CP.dashcamOnly)
    for ci in (interface(address=1), interface(b"39990+TLA+ZZZZ\0\0"), interface(car=CAR.HONDA_CIVIC)):
      self.assertTrue(ci.CP.dashcamOnly)
      self.assertIsNone(ci.CC.angle_sender)

  def frame(self, build=0x16, mode=1, flags=10, aligned=True, status=0, linear=0., omit=(), published=0., kph=72.):
    self.now += 10000
    self.safety.set_timer(self.now)
    data = {
      0x6A2: {"LINEAR_ANGLE": linear, "PUBLISHED_ANGLE": published, "REF_LATCHED": int(aligned)},
      0x6A4: {"REQUESTED_MODE": flags, "ACTIVE_MODE": mode, "BUILD_ID": build},
      0x18F: {"STEER_STATUS": status},
      0x158: {"XMISSION_SPEED": kph},
    }
    packets = []
    for parser in self.ci.can_parsers.values():
      for a in parser.addresses:
        if a in omit:
          continue
        msg = self.packer.make_can_msg(a, parser.bus, data.get(a, {}))
        packets.append(msg)
        if a in data and parser is self.pt:
          self.assertTrue(self.safety.safety_rx_hook(packet(*msg)))
    state, _ = self.ci.update([(self.now * 1000, packets)])
    return state

  def command(self, active=True, target=4.):
    cc = structs.CarControl(latActive=active)
    cc.actuators.steeringAngleDeg = target
    output, messages = self.ci.apply(cc.as_reader(), structs.CarControlSP(), self.now * 1000)
    steer, = [m for m in messages if m[0] == 0xE4]
    self.assertEqual(output.torque, 0.)
    self.assertEqual(output.torqueOutputCan, 0)
    return steer

  def tx(self, target=0, marker=V3_DRIVE):
    return self.safety.safety_tx_hook(packet(
      *hondacan.create_steering_control_v3(self.packer, self.ci.CC.CAN, target, marker)))

  def test_controller_and_panda(self):
    self.assertEqual(self.command()[1][2], V3_STANDBY)
    for _ in range(5):
      state = self.frame()
    self.assertTrue(state.canValid)
    self.assertFalse(state.steerFaultTemporary or state.steerFaultPermanent)
    self.ci.CC.angle_settings = ModifiedEpsSettings(min_steer_speed_mph=0)
    for _ in range(100):
      self.frame()
      self.safety.set_controls_allowed(True)
      msg = self.command()
      self.assertEqual(msg[1][2], V3_DRIVE)
      self.assertTrue(self.safety.safety_tx_hook(packet(*msg)))
    self.assertLess(int.from_bytes(msg[1][:2], "big", signed=True), 0)
    self.assertEqual(self.command(False)[1][:4], bytes([0, 0, V3_STANDBY, 0]))
    self.assertFalse(self.safety.safety_redundancy_fault)

  def test_bad_status_and_feedback(self):
    self.ci.CC.angle_settings = ModifiedEpsSettings(min_steer_speed_mph=0)
    for kw in (dict(build=0x0E), dict(build=0x17), dict(mode=0), dict(flags=14), dict(flags=0),
               dict(aligned=False), dict(status=4)):
      with self.subTest(**kw):
        self.frame(**kw)
        self.safety.set_controls_allowed(True)
        self.assertFalse(self.tx())
        self.assertEqual(self.command()[1][2], V3_STANDBY)
    for _ in range(12):
      self.frame(linear=30.)
    self.assertFalse(self.ci.CS.linear_angle.steer_ok)
    self.assertEqual(self.command()[1][2], V3_STANDBY)

  def test_lost_feedback(self):
    self.frame()
    for _ in range(6):
      self.frame(omit=(0x6A2,))
    self.assertFalse(self.ci.CS.linear_angle.steer_ok)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self.tx())
    for _ in range(52):
      self.frame(omit=(0x6A4,))
    self.assertFalse(self.ci.CS.eps_cal_status.angle_ready)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self.tx())

  def test_panda_limits(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self.tx())
    self.frame()
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.tx())
    self.assertTrue(self.tx(0, V3_STANDBY))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.tx())
    self.assertFalse(self.tx(100))
    self.assertFalse(self.tx(1, V3_STANDBY))
    self.assertFalse(self.tx(0, 0x0C))
    self.assertFalse(self.tx(0, 0x80))
    self.assertTrue(self.tx())
    self.assertFalse(all(self.tx() for _ in range(35)))
    self.configure(interface(enabled=False))
    self.safety.set_controls_allowed(True)
    self.assertFalse(self.tx())
    self.assertFalse(self.tx(0, V3_STANDBY))

  def test_startup_speed_and_rack_coordinates(self):
    for _ in range(5):
      self.frame(linear=1.5, published=1.7, kph=0.)
    self.assertAlmostEqual(self.ci.CS.out.steeringAngleDeg, 1.5)
    self.assertEqual(self.command()[1][2], V3_STANDBY)  # default minimum speed is 1 mph
    self.ci.CC.angle_settings = ModifiedEpsSettings(min_steer_speed_mph=0)
    self.assertEqual(self.command()[1][:3], b"\xff\xf1\x4c")
    self.frame(status=4)
    self.assertTrue(self.ci.CS.out.steerFaultTemporary)
    self.assertEqual(self.command()[1][2], V3_STANDBY)

  def test_loop_not_running(self):
    self.ci.CC.angle_settings = ModifiedEpsSettings(min_steer_speed_mph=0)
    for _ in range(12):
      self.frame(flags=8)
      self.command()
    self.assertFalse(self.ci.CS.eps_cal_status.angle_ready)
    self.assertEqual(self.command()[1][2], V3_STANDBY)

  def test_marker_integrity_and_lateral_only(self):
    self.frame()
    self.safety.set_controls_allowed(False)
    self.safety.set_controls_allowed_lateral(True)
    self.assertTrue(self.tx())
    frame = hondacan.create_steering_control_v3(self.packer, self.ci.CC.CAN, 0, V3_DRIVE)
    addr, data, bus = frame
    self.assertFalse(self.safety.safety_tx_hook(packet(addr, data, 2)))
    bad = bytearray(data)
    bad[-1] ^= 1
    self.assertFalse(self.safety.safety_tx_hook(packet(addr, bytes(bad), bus)))
    self.safety.set_controls_allowed_lateral(False)
    self.assertFalse(self.tx())

  def test_rate_setting(self):
    sender = self.ci.CC.angle_sender
    for _ in range(150):
      sender.update(True, 90., 0., 3., True, rate_limit_deg_s=10.)
    self.assertLessEqual(abs(sender.apply_rate), 10.)
    self.assertLessEqual(abs(sender.out_angle), 15.)
    self.assertEqual(sender.update(False, 90., -1., 3., True), (0, False))
    self.assertEqual(sender.out_angle, -1.)
