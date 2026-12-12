"""TVA Accord angle build 0x15 behind the Accord's CAN gateway: only the EPS's stock 0x14A / 0x18F / 0x1AB reach openpilot and
panda. The linear angle is the firmware map inverted from 0x14A (meps/tva_angle.py == panda honda_tva_linear_of), the status
comes from stock frames (meps/stock_status.py). Harness: test_accord_angle_mode.Car (real CarInterface, every 0xE4 through
libsafety)."""
import pytest

from opendbc.can import CANPacker
from opendbc.car.honda.meps import stock_status, tva_angle
from opendbc.car.honda.tests.test_accord_angle_mode import Car, accord, wire_of_linear
from opendbc.car.honda.tests.test_rdx_angle_mode import DRIVE, SAFETY, request
from opendbc.safety.tests.libsafety import libsafety_py


# --- the inverse ---

def test_inverse_of_the_firmware_map():
  # every motor count over +-160000 (past both locks): the inverse is within 2 counts (0.2 deg) of the 0x6A2 value of the same
  # motor sample, mostly exact (emulator, 15 windows: 75 % exact, 99.99 % within 1)
  exact = n = 0
  for d in range(-tva_angle.D_MAX, tva_angle.D_MAX + 1, 7):
    err = tva_angle.linear_raw(tva_angle.wire_of_d(d)) - tva_angle.theta_of_d(d)
    assert abs(err) <= 2, d
    exact += err == 0
    n += 1
  assert exact / n > 0.6


def test_inverse_known_points():
  assert tva_angle.linear_raw(0) == 0
  assert tva_angle.linear_raw(tva_angle.INVALID) is None
  # near centre the published and linear angles agree (unit slope there); far out the map's VGR shows
  assert tva_angle.linear_deg(-5.0) == pytest.approx(-5.0, abs=0.15)
  assert tva_angle.linear_deg(-90.0) == pytest.approx(-92.8, abs=0.15)
  assert tva_angle.linear_deg(90.0) == pytest.approx(92.8, abs=0.15)
  # monotonic to within one count
  prev = None
  for w in range(-4900, 4900):
    v = tva_angle.linear_raw(w)
    if prev is not None:
      assert v >= prev - 1, w
    prev = v


def test_panda_inverse_is_bit_identical():
  SAFETY.set_safety_hooks(int(accord().CP.safetyConfigs[-1].safetyModel.raw), int(accord().CP.safetyConfigs[-1].safetyParam))
  packer = CANPacker("honda_civic_hatchback_ex_2017_can_generated")
  cnt = 0
  for w in list(range(-5600, 5601, 13)) + [-1, 1, 229, 230, 231]:
    for _ in range(6):
      cnt = (cnt + 1) % 4
      addr, dat, bus = packer.make_can_msg("STEERING_SENSORS", 1, {"STEER_ANGLE": w / -10., "STEER_SENSOR_STATUS_1": 1,
                                                                   "STEER_SENSOR_STATUS_2": 1, "STEER_SENSOR_STATUS_3": 1, "COUNTER": cnt})
      SAFETY.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    assert SAFETY.get_angle_meas_min() == SAFETY.get_angle_meas_max() == tva_angle.linear_raw(w), w


# --- carState / panda on the gateway car ---

def test_gateway_car_reads_0x14a_never_0x6a2():
  ci = accord()
  assert ci.CS.eps_cal_status.stock and ci.CS.linear_angle.from_14a
  car = Car(ci, wheel=-37.0)
  for _ in range(6):
    cs, *_ = car.step(False, 0.)
  assert cs.steeringAngleDeg == pytest.approx(-37.0, abs=0.1) and not cs.steerFaultTemporary
  meas = SAFETY.get_angle_meas_max()
  # a 0x6A2 on the EPS bus (were the gateway to pass one) feeds neither carState nor panda
  for i in range(6):
    addr, dat, bus = car.packer.make_can_msg("EPS_LINEAR_ANGLE", car.bus.pt, {"LINEAR_ANGLE": 200., "PUBLISHED_ANGLE": 200.,
                                                                              "COUNTER": i % 4})
    SAFETY.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
  assert SAFETY.get_angle_meas_max() == meas
  cs, *_ = car.step(False, 0.)
  assert cs.steeringAngleDeg == pytest.approx(-37.0, abs=0.1)


@pytest.mark.parametrize("v", [5., 25.])
def test_sensor_status_5_never_steers(v):
  # before the EEPROM neutral is restored the firmware publishes 0x14A = 0 with status 5 whatever the wheel angle
  car = Car(accord(), v=v, wheel=20.)
  car.ref_latched = 0
  for i in range(40):
    cs, dat, ok, _ = car.step(True, 20.)
    assert ok and not request(dat), i
  assert cs.steerFaultTemporary and car.ci.CS.linear_angle.fault_reason == "linear_angle_not_aligned"
  # panda: no measured angle, so an angle frame is blocked
  assert not SAFETY.safety_tx_hook(libsafety_py.make_CANPacket(0xE4, car.bus.lkas, bytes([0xFF, 0x38, DRIVE, 0x00, 0x00])))


def test_status_drop_mid_drive_stops_steering():
  car = Car(accord(), v=15.)
  for _ in range(30):
    _, dat, ok, target = car.step(True, 3.)
    assert ok
    car.wheel = target
  assert request(dat)
  car.ref_latched = 0
  for i in range(3):
    cs, dat, ok, _ = car.step(True, 3.)
    assert ok, i
  assert not request(dat) and cs.steerFaultTemporary


# --- stock status ---

def test_loop_allowance_covers_the_measured_reengage():
  # STEER_CONTROL_ACTIVE 159 frames after the request (the longest re-engage the emulator measured): no fault
  car = Car(accord(), v=15.)
  car.ctrl_lag = 159
  for _ in range(6):
    car.step(False, 0.)
  for i in range(300):
    cs, dat, ok, target = car.step(True, 2.)
    assert ok and not cs.steerFaultTemporary, i
    car.wheel = target
  assert request(dat)


def test_loop_never_running_faults_after_the_allowance():
  # as the 0x6A4 interlock: the fault drops the request (one frame), the EPS sees a fresh engage, the allowance restarts
  car = Car(accord(), v=15.)
  car.ctrl_lag = -1
  for _ in range(6):
    car.step(False, 0.)
  faults = []
  for i in range(2 * stock_status.LOOP_START_FRAMES + 10):
    cs, dat, ok, target = car.step(True, 2.)
    assert ok, i
    car.wheel = target
    if cs.steerFaultTemporary:
      faults.append((i, car.ci.CS.eps_cal_status.fault, request(dat)))
  first = stock_status.LOOP_START_FRAMES + 1   # the request goes out on frame 0, counted from frame 1
  assert faults[0] == (first, "loop_not_running", False)
  assert [f[0] for f in faults] == [first, 2 * first + 1]   # one dropped frame, then the next full allowance


def test_output_disabled_faults():
  car = Car(accord(), v=15.)
  for _ in range(20):
    car.step(True, 2.)
  car.out_disabled = 1
  for _ in range(3):
    cs, dat, ok, _ = car.step(True, 2.)
  assert cs.steerFaultTemporary and car.ci.CS.eps_cal_status.fault == "output_disabled" and not request(dat)


def _engaged(v=15.):
  car = Car(accord(), v=v)
  for _ in range(50):
    _, dat, ok, target = car.step(True, 0.)
    assert ok
    car.wheel = target
  assert request(dat)
  return car


def test_tracking_trips_on_a_silent_eps_fault():
  # the EPS's own fault zeroes its output and leaves every stock signal as it was: the wheel stops while the plan moves away
  car = _engaged()
  car.motor = 0
  plan, tripped_at = 0., None
  for i in range(stock_status.TRACK_FRAMES + 150):
    plan = min(plan + 0.2, 25.)
    cs, dat, ok, _ = car.step(True, plan)    # car.wheel stays: nothing steers it
    assert ok, i
    if cs.steerFaultTemporary and tripped_at is None:
      tripped_at, fault = i, car.ci.CS.eps_cal_status.fault
  # the bound (3 deg + 15 %) is crossed ~20-30 frames into the ramp (the sender's rate limit trails the plan), then
  # TRACK_FRAMES of a still wheel and an idle motor
  assert stock_status.TRACK_FRAMES + 10 <= tripped_at <= stock_status.TRACK_FRAMES + 50
  assert fault == "not_following"


def test_tracking_trip_drops_the_request_for_the_hold_then_rearms():
  car = _engaged()
  car.motor = 0
  for _ in range(stock_status.TRACK_FRAMES + 60):
    cs, dat, ok, _ = car.step(True, 25.)
    assert ok
  assert cs.steerFaultTemporary and not request(dat)   # no request: the EPS clears its fault latch
  car.motor = None
  sent = []
  for _ in range(stock_status.TRACK_HOLD_FRAMES + 50):
    cs, dat, ok, target = car.step(True, 25.)
    assert ok
    sent.append(request(dat))
    car.wheel = target
  assert not any(sent[:stock_status.TRACK_HOLD_FRAMES - 60]) and sent[-1] and not cs.steerFaultTemporary


def test_tracking_ignores_an_override_hold():
  # the EPS's override law holds output at 0 after a release while the wheel trails the plan (emulator: the count peaks at 70)
  car = _engaged()
  car.motor = 0
  car.wheel = 30.
  for i in range(80):
    cs, dat, ok, _ = car.step(True, 0.)
    assert ok and not cs.steerFaultTemporary, i
  car.motor = None
  for i in range(300):
    cs, dat, ok, target = car.step(True, 0.)
    assert ok and not cs.steerFaultTemporary, i
    car.wheel += 0.3 * (target - car.wheel)


def test_tracking_ignores_a_moving_wheel_that_lags():
  # 12-06 road test: the wheel trails a fast target swing by more than the bound for 1.6 s while it moves at ~11 deg/s and
  # 0x1AB MOTOR_TORQUE reads 0 (the car reports <= 10 on most steering frames): the loop is working, never "not following"
  car = _engaged(v=7.5)
  car.motor = 0
  target = 0.
  for i in range(stock_status.TRACK_FRAMES + 150):
    target = max(target - 0.25, -60.)          # 25 deg/s target swing
    cs, dat, ok, _ = car.step(True, target)
    assert ok, i
    car.wheel -= 0.11                         # the wheel follows at 11 deg/s, falling further behind
    assert not cs.steerFaultTemporary, i
  assert request(dat)


def test_tracking_trips_once_a_lagging_wheel_stops():
  # the same lag with the wheel stopped (the EPS's loop has faulted): trips within TRACK_FRAMES + a few frames of stopping
  car = _engaged(v=7.5)
  car.motor = 0
  for _ in range(60):
    car.step(True, -20.)
    car.wheel -= 0.11
  tripped_at = None
  for i in range(stock_status.TRACK_FRAMES + 40):
    cs, dat, ok, _ = car.step(True, -20.)       # wheel held still now
    assert ok, i
    if cs.steerFaultTemporary and tripped_at is None:
      tripped_at = i
  assert tripped_at is not None and tripped_at <= stock_status.TRACK_FRAMES + 5
  assert car.ci.CS.eps_cal_status.fault == "not_following"


def test_tracking_disarmed_while_pressed():
  # a press (above the press threshold) is the driver steering: never "not following"
  car = _engaged()
  car.motor = 0
  car.wheel = 20.
  for i in range(stock_status.TRACK_FRAMES + 50):
    cs, dat, ok, _ = car.step(True, 0., pressed=True, torque=3000.)
    assert ok, i
  assert car.ci.CS.eps_cal_status.fault != "not_following"


def test_wire_of_linear_round_trips():
  for deg in (-300., -45.5, -0.3, 0., 0.3, 12.1, 180., 390.):
    assert tva_angle.linear_deg(wire_of_linear(deg) / -10.) == pytest.approx(deg, abs=0.1)
