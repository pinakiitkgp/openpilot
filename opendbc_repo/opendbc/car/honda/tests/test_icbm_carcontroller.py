from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR, CruiseButtons

SCM_BUTTONS = 0x296


def _ci(counter=0, send=2):
  cp = CarInterface.get_params(CAR.HONDA_CIVIC_BOSCH, gen_empty_fingerprint(), [], False, False, False)
  assert not cp.openpilotLongitudinalControl
  ci = CarInterface(cp)
  ci.update([])
  ci.CS.icbm_send_button, ci.CS.icbm_counter_sync, ci.CS.scm_buttons_counter = send, True, counter
  return ci


def _scm(frames):
  return [f for f in frames if f[0] == SCM_BUTTONS]


def _apply(ci, tick, cancel=False, resume=False):
  cc = structs.CarControl(enabled=True)
  cc.cruiseControl.cancel, cc.cruiseControl.resume = cancel, resume
  return _scm(ci.apply(cc.as_reader(), 1_000_000_000 + tick * 10_000_000)[1])


def test_icbm_frame_carries_synced_counter():
  ci = _ci(counter=1)
  frames = _apply(ci, 0)
  assert len(frames) == 1
  dat = frames[0][1]
  assert (dat[3] >> 4) & 3 == 2  # car counter 1 + 1
  assert dat[0] >> 5 == CruiseButtons.DECEL_SET


def test_cancel_and_resume_take_priority_over_icbm():
  ci = _ci()
  assert _apply(ci, 0, cancel=True)[0][1][0] >> 5 == CruiseButtons.CANCEL
  assert _apply(ci, 1, resume=True)[0][1][0] >> 5 == CruiseButtons.RES_ACCEL


def test_no_icbm_frame_when_idle_or_no_counter():
  ci = _ci(send=0)
  assert _apply(ci, 0) == []
  ci = _ci(counter=-1)
  assert all(_apply(ci, t) == [] for t in range(8))
