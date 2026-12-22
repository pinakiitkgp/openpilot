from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET, VCruiseHelper

ButtonType = car.CarState.ButtonEvent.Type


def _cs(stock_kph=80.0, v_ego_kph=80.0, gas=False, events=()):
  return SimpleNamespace(cruiseState=SimpleNamespace(available=True, speed=stock_kph * CV.KPH_TO_MS, speedCluster=stock_kph * CV.KPH_TO_MS,
                                                     enabled=True, standstill=False),
                         vEgo=v_ego_kph * CV.KPH_TO_MS, gasPressed=gas, buttonEvents=list(events), standstill=False,
                         buttonEnable=False)


def _helper(icbm=True):
  return VCruiseHelper(SimpleNamespace(pcmCruise=True, openpilotLongitudinalControl=False, brand="honda", minEnableSpeed=0.0), icbm=icbm)


def test_ceiling_adopts_stock_set_speed_while_disengaged():
  h = _helper()
  h.update_v_cruise(_cs(80.0), False, True)
  assert abs(h.v_cruise_kph - 80.0) < 1e-6


def _walked_down_then_cancelled():
  h = _helper()
  h.update_v_cruise(_cs(80.0), False, True)
  h.update_v_cruise(_cs(80.0), True, True)
  h.update_v_cruise(_cs(60.0), True, True)  # ICBM walked the dash down
  h.update_v_cruise(_cs(60.0), False, True)  # driver cancels
  return h


def test_disengaged_ceiling_holds_when_dash_was_walked_down():
  # Old pr10 cruise.py:98 keeps v_cruise_kph_last; the ceiling is not overwritten by the lowered dash
  h = _walked_down_then_cancelled()
  assert abs(h.v_cruise_kph - 80.0) < 1e-6


def test_res_restores_driver_ceiling_not_lowered_dash():
  # Old pr10 cruise.py:240-241: initialized + RES -> v_cruise_kph_last
  h = _walked_down_then_cancelled()
  res = car.CarState.ButtonEvent(type=ButtonType.resumeCruise, pressed=False)
  h.initialize_v_cruise(_cs(60.0, events=[res]), False, resume=True)
  assert abs(h.v_cruise_kph - 80.0) < 1e-6


def test_set_adopts_dash_speed():
  # Old pr10 cruise.py:253-254: SET/- adopts speedCluster
  h = _walked_down_then_cancelled()
  h.initialize_v_cruise(_cs(60.0), False, resume=False)
  assert abs(h.v_cruise_kph - 60.0) < 1e-6


def test_long_press_snaps_to_mph_grid():
  # Old pr10 cruise.py:197-201: 50 mph (80.467 kph) snaps to the 1.6 kph grid before the held step
  h = _helper()
  h.v_cruise_kph = 80.467
  h.adjust_v_cruise(ButtonType.accelCruise, _cs(80.467), False, long_press=True)
  assert abs(h.v_cruise_kph - 88.0) < 1e-6  # 55 mph on the grid, not 88.5


def test_ceiling_holds_when_stock_set_speed_is_walked_down_while_engaged():
  h = _helper()
  h.update_v_cruise(_cs(80.0), False, True)
  h.update_v_cruise(_cs(80.0), True, True)
  h.update_v_cruise(_cs(60.0), True, True)  # ICBM presses lowered the stock set; the ceiling stays the driver's
  assert abs(h.v_cruise_kph - 80.0) < 1e-6


def test_gas_release_above_ceiling_raises_ceiling_to_vego():
  h = _helper()
  h.update_v_cruise(_cs(80.0), False, True)
  h.update_v_cruise(_cs(80.0, v_ego_kph=95.0, gas=True), True, True)
  h.update_v_cruise(_cs(80.0, v_ego_kph=95.0, gas=False), True, True)
  assert abs(h.v_cruise_kph - 95.0) < 1e-6


def test_without_icbm_ceiling_follows_pcm():
  h = _helper(icbm=False)
  h.update_v_cruise(_cs(60.0), True, True)
  assert abs(h.v_cruise_kph - 60.0) < 1e-6 and h.v_cruise_kph < V_CRUISE_UNSET


def test_driver_press_moves_ceiling_but_stock_set_speed_changes_do_not():
  h = _helper()
  h.update_v_cruise(_cs(80.0), False, True)
  h.update_v_cruise(_cs(80.0), True, True)
  for _ in range(50):  # ICBM walking the stock set speed down: no buttonEvents (the panda TX echo is src+0x80, dropped by the parser)
    h.update_v_cruise(_cs(70.0), True, True)
  assert abs(h.v_cruise_kph - 80.0) < 1e-6
  press = car.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=True)
  release = car.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)
  h.update_v_cruise(_cs(70.0, events=[press]), True, True)
  h.update_v_cruise(_cs(70.0, events=[release]), True, True)
  assert h.v_cruise_kph < 80.0


def _head_cruise():
  import importlib.util
  import subprocess
  import tempfile
  try:
    src = subprocess.run(["git", "show", "HEAD:openpilot/selfdrive/car/cruise.py"], capture_output=True, text=True, check=True).stdout
  except (subprocess.CalledProcessError, OSError):
    return None
  with tempfile.NamedTemporaryFile("w", suffix=".py", delete=False) as f:
    f.write(src)
  spec = importlib.util.spec_from_file_location("head_cruise", f.name)
  assert spec is not None and spec.loader is not None
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def _seq(h, slc_enabled):
  out = []
  for stock, enabled in ((80.0, False), (80.0, True), (70.0, True), (70.0, True)):
    h.update_v_cruise(_cs(stock), enabled, True, slc_enabled=slc_enabled)
    out.append((h.v_cruise_kph, h.v_cruise_cluster_kph))
  out.append(h.initialize_v_cruise(_cs(70.0), False, slc_target_mps=15.0, is_metric=True))
  out.append(h.v_cruise_kph)
  return out


def test_icbm_off_matches_head_cruise_behaviour():
  head = _head_cruise()
  if head is None:
    return
  for pcm, olc in ((True, False), (True, True), (False, True)):
    cp = SimpleNamespace(pcmCruise=pcm, openpilotLongitudinalControl=olc, brand="honda", minEnableSpeed=0.0)
    for slc in (False, True):
      assert _seq(VCruiseHelper(cp, icbm=False), slc) == _seq(head.VCruiseHelper(cp), slc)


def test_icbm_on_slc_gates_open_and_target_lowers_or_raises_ceiling():
  h = _helper()
  h.update_v_cruise(_cs(80.0), False, True, slc_enabled=True)
  assert h.slc_pcm
  assert h.initialize_v_cruise(_cs(80.0), False, slc_target_mps=15.0, is_metric=True) is True
  assert abs(h.v_cruise_kph - 54.0) < 1e-6  # SLC sets the software set speed
  h.apply_slc_target(30.0, True)  # alpha-long behavior: SLC may also raise it above the driver's speed
  assert abs(h.v_cruise_kph - 108.0) < 1e-6
  stock = VCruiseHelper(SimpleNamespace(pcmCruise=True, openpilotLongitudinalControl=False, brand="honda", minEnableSpeed=0.0), icbm=False)
  stock.update_v_cruise(_cs(80.0), False, True, slc_enabled=True)
  assert not stock.slc_pcm  # ICBM is the only thing that opens it on stock ACC


def test_icbm_slc_raises_engage_speed_above_dash():
  h = _helper()
  h.update_v_cruise(_cs(80.0), False, True, slc_enabled=True)
  assert h.initialize_v_cruise(_cs(80.0), False, slc_target_mps=30.0, is_metric=True) is True
  assert abs(h.v_cruise_kph - 108.0) < 1e-6
  assert h.icbm_settle_frames == 0  # adopting SLC skips the dash-settle window, so the dash cannot pull it back
  h.update_v_cruise(_cs(80.0), True, True, slc_enabled=True)
  assert abs(h.v_cruise_kph - 108.0) < 1e-6


def test_icbm_slc_off_or_no_target_keeps_native_set():
  for slc_enabled, target in ((False, 15.0), (True, None)):
    h = _helper()
    h.update_v_cruise(_cs(80.0), False, True, slc_enabled=slc_enabled)
    assert h.slc_pcm is slc_enabled
    assert h.initialize_v_cruise(_cs(80.0), False, slc_target_mps=target, is_metric=True) is False
    assert abs(h.v_cruise_kph - 80.0) < 1e-6  # engage adopts the dash speed


def test_opLong_pcm_cruise_without_icbm_keeps_native_set():
  # bob-unify-car also opens slc_pcm for opLong PCM cars through ToyotaCruise; ATM does not port that.
  h = VCruiseHelper(SimpleNamespace(pcmCruise=True, openpilotLongitudinalControl=True, brand="toyota", minEnableSpeed=0.0), icbm=False)
  h.update_v_cruise(_cs(80.0), False, True, slc_enabled=True)
  assert not h.slc_pcm
  assert h.initialize_v_cruise(_cs(80.0), False, slc_target_mps=15.0, is_metric=True) is False


MPH = 1 / CV.KPH_TO_MPH


def _engage(pre_mph, new_mph, lag, events=(), prior_mph=None):
  """Honda: cruiseState.enabled turns true, speedCluster shows the new SET value `lag` frames later."""
  h = _helper()
  prior = prior_mph if prior_mph is not None else pre_mph
  h.update_v_cruise(_cs(prior * MPH), False, False)  # disengaged, driver ceiling adopted from the dash
  if prior != pre_mph:
    h.v_cruise_kph = prior * MPH
    h.update_v_cruise(_cs(pre_mph * MPH), False, False)  # held while disengaged
  prev = _cs(pre_mph * MPH, events=events)
  h.update_v_cruise(_cs(pre_mph * MPH), True, False)
  h.initialize_v_cruise(prev, False, resume=None, is_metric=False)
  settling = []
  for _ in range(lag):
    h.update_v_cruise(_cs(pre_mph * MPH), True, False)
    settling.append(h.icbm_settling)
  h.update_v_cruise(_cs(new_mph * MPH), True, False)
  return h, settling


def test_set_engage_adopts_dash_that_updates_late():
  # route 114 engages at 553.8 s (40 -> 45), 196.7 s (50 -> 35), 1309.5 s (43 -> 33)
  for pre, new, lag in ((40, 45, 1), (50, 35, 2), (43, 33, 3)):
    h, settling = _engage(pre, new, lag)
    assert all(settling)  # ICBM sends no press while the dash is stale
    assert abs(h.v_cruise_kph - new * MPH) < 1e-6 and not h.icbm_settling


def test_settle_window_ends_after_one_second_and_driver_presses_move_ceiling():
  h, _ = _engage(40, 40, 1)
  for _ in range(120):
    h.update_v_cruise(_cs(40 * MPH), True, False)
  assert not h.icbm_settling
  h.update_v_cruise(_cs(30 * MPH), True, False)  # ICBM walked the dash: the ceiling no longer follows it
  assert abs(h.v_cruise_kph - 40 * MPH) < 1e-6


def test_res_engage_restores_ceiling_and_still_blocks_presses():
  res = car.CarState.ButtonEvent(type=ButtonType.resumeCruise, pressed=False)
  h, settling = _engage(35, 35, 2, events=[res], prior_mph=50)
  assert settling and all(settling)
  assert abs(h.v_cruise_kph - 50 * MPH) < 1e-6


def test_no_button_engage_adopts_dash_not_remembered_ceiling():
  h, _ = _engage(35, 35, 2, prior_mph=50)
  assert abs(h.v_cruise_kph - 35 * MPH) < 1e-6


def test_caller_sends_no_press_while_settling():
  from openpilot.starpilot.car.honda import icbm_caller
  from openpilot.starpilot.car.honda.tests.test_icbm_caller import RealSM, _card, _cc, NOW
  h, _ = _engage(40, 45, 1)
  h.icbm_settle_frames = 5
  card = _card(RealSM())
  card.v_cruise_helper = h
  cs = _cs(40 * MPH)
  cs.vCruise, cs.brakePressed = 100.0, False
  icbm_caller.update(card, cs, _cc(), NOW)
  assert card.CI.CS.icbm_send_button == 0 and card.CI.CS.icbm_v_target == 0.0


def _burst(is_metric, presses=6):
  h = _helper()
  h.update_v_cruise(_cs(56.0), False, is_metric)
  h.update_v_cruise(_cs(56.0), True, is_metric)
  for _ in range(presses):  # route 265 790.5: held decel presses
    h.adjust_v_cruise(ButtonType.decelCruise, _cs(56.0), is_metric, long_press=True)
  return h


def test_decel_burst_stops_at_honda_floor_and_plus_gives_floor_plus_one_mph():
  h = _burst(False)
  assert abs(h.v_cruise_kph - 25 * 1.6) < 1e-6
  h.adjust_v_cruise(ButtonType.accelCruise, _cs(56.0), False)
  assert abs(h.v_cruise_kph - 26 * 1.6) < 1e-6


def test_metric_decel_burst_stops_at_40_kph():
  h = _burst(True, presses=12)
  assert h.v_cruise_kph == 40.0
  h.adjust_v_cruise(ButtonType.accelCruise, _cs(56.0), True)
  assert h.v_cruise_kph == 41.0


def test_res_after_burst_restores_floor_not_8():
  h = _burst(False)
  h.update_v_cruise(_cs(60.0), False, False)  # cancel
  assert abs(h.v_cruise_kph - 40.0) < 1e-6
  h.initialize_v_cruise(_cs(60.0, events=[car.CarState.ButtonEvent(type=ButtonType.resumeCruise, pressed=False)]), False, resume=True)
  assert abs(h.v_cruise_kph - 40.0) < 1e-6


def test_icbm_off_still_clips_at_v_cruise_min():
  h = _helper(icbm=False)
  assert h.floor_kph == 8


def _custom_steps(short=5.0, held=10.0):
  from openpilot.starpilot.longitudinal.cruise_intervals import CruiseIntervals
  h = _helper()
  h.intervals = CruiseIntervals(short, held)
  return h


def _engaged_mph(h, mph):
  kph = round(mph * 1.6, 1)
  h.update_v_cruise(_cs(kph), False, False)
  h.update_v_cruise(_cs(kph), True, False)
  return kph


def _press(h, kind, dash_kph, hold_frames=0):
  """A driver press through update_v_cruise: rising edge, optional held frames, release."""
  down = car.CarState.ButtonEvent(type=kind, pressed=True)
  up = car.CarState.ButtonEvent(type=kind, pressed=False)
  h.update_v_cruise(_cs(dash_kph, events=[down]), True, False)
  for _ in range(hold_frames):
    h.update_v_cruise(_cs(dash_kph), True, False)
  h.update_v_cruise(_cs(dash_kph, events=[up]), True, False)


def test_icbm_custom_steps_short_press_steps_ceiling_by_short_interval():
  h = _custom_steps()
  dash = _engaged_mph(h, 55)
  h.update_v_cruise(_cs(dash), True, False)
  _press(h, ButtonType.accelCruise, dash)
  assert abs(h.v_cruise_kph - 60 * 1.6) < 1e-6
  _press(h, ButtonType.decelCruise, dash + 1.6)  # stock dash moved by its own 1 mph step; the ceiling does not follow it
  assert abs(h.v_cruise_kph - 55 * 1.6) < 1e-6


def test_icbm_custom_steps_long_press_steps_ceiling_by_held_interval():
  h = _custom_steps()
  dash = _engaged_mph(h, 60)
  h.update_v_cruise(_cs(dash), True, False)
  _press(h, ButtonType.accelCruise, dash, hold_frames=60)  # past CRUISE_LONG_PRESS: one held step, release ends the long press
  assert abs(h.v_cruise_kph - 70 * 1.6) < 1e-6
  assert h.v_cruise_cluster_kph == h.v_cruise_kph


def test_icbm_custom_steps_stop_at_honda_floor():
  h = _custom_steps()
  _engaged_mph(h, 35)
  h.adjust_v_cruise(ButtonType.decelCruise, _cs(56.0), False, long_press=True)
  assert round(h.v_cruise_kph * CV.KPH_TO_MPH) == 30  # partial-interval snap uses the exact mph factor (48.3 kph), still 30 mph on the dash
  h.adjust_v_cruise(ButtonType.decelCruise, _cs(56.0), False, long_press=True)
  assert abs(h.v_cruise_kph - 25 * 1.6) < 1e-6  # 20 mph requested, clipped at the 25 mph dash floor
  h.adjust_v_cruise(ButtonType.decelCruise, _cs(56.0), False)
  assert abs(h.v_cruise_kph - 25 * 1.6) < 1e-6
  h.adjust_v_cruise(ButtonType.accelCruise, _cs(56.0), False)
  assert round(h.v_cruise_kph * CV.KPH_TO_MPH) == 30


def test_icbm_custom_steps_metric_floor_is_40_kph():
  h = _custom_steps()
  h.update_v_cruise(_cs(50.0), False, True)
  h.update_v_cruise(_cs(50.0), True, True)
  h.adjust_v_cruise(ButtonType.decelCruise, _cs(50.0), True, long_press=True)
  assert h.v_cruise_kph == 40.0
  h.adjust_v_cruise(ButtonType.decelCruise, _cs(50.0), True)
  assert h.v_cruise_kph == 40.0
