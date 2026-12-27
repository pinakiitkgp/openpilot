"""A Honda Bosch radar is not silenced (selfdrived stays uninitialized) until the engine has run for a while."""
from types import SimpleNamespace
from typing import Any, cast
from unittest.mock import patch

import pytest

from opendbc.car.honda.values import CAR, HondaFlags
from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.selfdrived import HONDA_ENGINE_ON_FRAMES, SelfdriveD, honda_radar_needs_engine


def car_params(flags=HondaFlags.BOSCH, brand='honda', long=True, passive=False, model=CAR.HONDA_CIVIC_BOSCH):
  return car.CarParams.new_message(brand=brand, carFingerprint=model, flags=int(flags), openpilotLongitudinalControl=long, passive=passive)


@pytest.mark.parametrize('cp,expected', [
  (car_params(), True),
  (car_params(HondaFlags.BOSCH | HondaFlags.HYBRID), False),
  (car_params(HondaFlags.BOSCH | HondaFlags.BOSCH_RADARLESS), False),
  (car_params(HondaFlags.NIDEC), False),
  (car_params(long=False), False),
  (car_params(passive=True), False),
  (car_params(brand='toyota'), False),
  (car_params(model=CAR.HONDA_E), False),
  (car_params(model=CAR.HONDA_E_ADVANCE), False),
])
def test_only_cars_whose_radar_is_silenced_wait(cp, expected):
  assert honda_radar_needs_engine(cp) is expected


class Sources:
  frame = 0
  valid = alive = freq_ok = {}

  def __init__(self, checks_ok):
    self.checks_ok = checks_ok
    self.ignore_alive, self.ignore_valid = [], []

  def update(self, _):
    self.frame += 1

  def all_checks(self):
    return self.checks_ok

  def __getitem__(self, key):
    assert key == 'pandaStates'
    return []


def first_initialized_frame(rpm, speed=lambda f: 0., can_valid=lambda f: True, required=True, checks_ok=True, frames=6000):
  """Runs the real data_sample at 100 Hz; rpm, speed and can_valid are functions of the frame."""
  drive = cast(Any, SelfdriveD.__new__(SelfdriveD))
  drive.sm = Sources(checks_ok)
  drive.initialized = drive.enabled = drive.axis_transport_required = False
  drive.engine_hold_required = required
  drive.aol_car_state_log_ns = 0
  drive.car_state_sock = drive.CS_prev = None

  def recv(_):
    frame = drive.sm.frame + 1
    cs = car.CarState.new_message(canValid=can_valid(frame), vEgo=float(speed(frame)))
    cs.deprecated.engineRpm = float(rpm(frame))
    return SimpleNamespace(carState=cs, logMonoTime=frame * 10_000_000, valid=True)

  with patch.object(selfdrived.messaging, 'recv_one', recv), \
       patch.object(selfdrived.VisionIpcClient, 'available_streams', return_value=[], create=True), \
       patch.object(selfdrived.cloudlog, 'event'):
    while drive.sm.frame < frames:
      drive.data_sample()
      if drive.initialized:
        return drive.sm.frame, drive
  return None, drive


def test_engine_already_running_adds_no_wait():
  assert first_initialized_frame(lambda f: 900)[0] == 1
  # a not yet valid first carState reads 0 rpm and must not start the wait
  assert first_initialized_frame(lambda f: 900 if f > 5 else 0, can_valid=lambda f: f > 5, checks_ok=False)[0] == 601


@pytest.mark.parametrize('checks_ok', [True, False])
def test_engine_off_waits_past_the_startup_timeout(checks_ok):
  assert first_initialized_frame(lambda f: 0, checks_ok=checks_ok)[0] is None


def test_silenced_only_after_the_engine_ran_for_the_measured_time():
  frame, drive = first_initialized_frame(lambda f: 900 if f > 3000 else 0)
  assert frame == 3000 + HONDA_ENGINE_ON_FRAMES
  # the panda safety mode is only set after this, so its 10 s allowance starts here
  assert drive.engine_hold_until_frame == frame


def test_stall_restarts_the_wait():
  assert first_initialized_frame(lambda f: 900 if f > 3000 and f != 3500 else 0)[0] == 3500 + HONDA_ENGINE_ON_FRAMES


def test_moving_car_is_not_held_by_a_missing_rpm():
  assert first_initialized_frame(lambda f: 0, speed=lambda f: 5. if f > 1000 else 0.)[0] == 1000 + HONDA_ENGINE_ON_FRAMES


def test_other_cars_do_not_wait():
  assert first_initialized_frame(lambda f: 0, required=False)[0] == 1
