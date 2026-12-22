#!/usr/bin/env python3
import os
import time
from collections import deque

from opendbc.car.structs import car
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.starpilot.conditional_mode.projection import paired_clocks_ns
from openpilot.starpilot.feature_runtime import slc_transport_capable
from openpilot.starpilot.longitudinal.lead_takeoff_op import OpLeadTakeoff
from openpilot.starpilot.longitudinal.lead_takeoff_preferences import TakeoffPreferences
from openpilot.starpilot.longitudinal.upstream import force_stop_port, lane_change_gap_port, wheel_coast_port
from openpilot.starpilot.longitudinal.upstream.mpc import get_T_FOLLOW
from openpilot.starpilot.longitudinal.upstream.planner import LongitudinalPlanner
from openpilot.starpilot.speed_limits.planner_host import (
  SLC_ACTIONS, SLC_CRUISE_EVENTS, SavedSlcLifecycle, action_from_message, cruise_event_from_message, receive_slc_events,
)
import openpilot.cereal.messaging as messaging


def main():
  config_realtime_process(5, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)
  from openpilot.starpilot.car.honda.icbm_planner import IcbmSubMaster, icbm_planner_active, planner_cp
  # shortcut: card and plannerd each read ICBM once at start, a moment apart; a flip inside that window at ignition can leave them
  # disagreeing until the next start. Upgrade if it is ever seen.
  icbm_planner = icbm_planner_active(CP, params)  # stock-ACC Honda: plan as if op-long, ICBM walks the set speed
  if icbm_planner:
    CP = planner_cp(CP)

  ldw = LaneDepartureWarning()
  from openpilot.starpilot.longitudinal.developer_tuning import read_tuning
  from openpilot.starpilot.longitudinal.downhill_coast import read_surplus
  # Faster Lead Takeoff for the upstream planner (StarPilot plannerd's TakeoffPreferences, selfdrive/controls/plannerd.py:370)
  takeoff_preferences = TakeoffPreferences(params) if CP.openpilotLongitudinalControl else None
  longitudinal_planner = LongitudinalPlanner(CP, developer_tuning=read_tuning(params, CP),
                                             lead_takeoff=OpLeadTakeoff(takeoff_preferences) if takeoff_preferences is not None else None)
  downhill_available = (not icbm_planner and CP.openpilotLongitudinalControl and
                        not any(getattr(CP, k, False) for k in ('passive', 'dashcamOnly', 'notCar')))
  downhill_next_ns = 0
  replay = 'REPLAY' in os.environ
  slc = SavedSlcLifecycle(params, CP, os.environ) if slc_transport_capable(CP, os.environ) else None
  # FORCE STOP PORT (alpha): None, and the planner stock, unless the Force Stop setting is on at start.
  force_stop = force_stop_port.create(params, CP, icbm_planner=icbm_planner)
  cloudlog.info("plannerd force stop port: %s", "on" if force_stop is not None else "off")
  # The companion's braking bit carries the same car gate as the StarPilot planner's forceStopBraking.
  force_stop_distance_braking = False
  if force_stop is not None:
    from openpilot.starpilot.longitudinal.enhanced_stop_braking import eligible as distance_braking_eligible
    force_stop_distance_braking = distance_braking_eligible(CP)
  # WHEEL COAST PORT: None, and the planner stock, unless the car has openpilot long and wheel-button support (never on the ICBM planner).
  wheel = wheel_coast_port.create(params, CP, icbm=icbm_planner)
  cloudlog.info("plannerd wheel coast port: %s", "on" if wheel is not None else "off")
  # LANE-CHANGE GAP PORT: None, and the planner stock, unless openpilot long is on and the planner is not the ICBM one; the saved setting decides, live.
  lane_gap = lane_change_gap_port.create(params, CP, icbm=icbm_planner)
  cloudlog.info("plannerd lane change gap port: %s", "on" if lane_gap is not None else "off")
  native_inputs = ['carControl', 'carState', 'controlsState', 'vehicleParameters', 'radarState', 'modelV2', 'selfdriveState']
  optional = ['deviceState'] if slc is not None else []
  if slc is not None:
    slc.refresh(0)
    optional.extend(slc.source_services())
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance'] + (['slcState'] if optional else [])
                           + (['starpilotLongitudinalPlan'] if force_stop is not None else []))
  stop_inputs = [name for name in force_stop_port.SERVICES if name not in optional] if force_stop is not None else []
  # the takeoff port keys its state on the drive id, so it needs deviceState even with SLC and Force Stop off
  device_only = (['deviceState'] if (takeoff_preferences is not None or wheel is not None) and 'deviceState' not in optional + stop_inputs
                 else [])
  unchecked = optional + stop_inputs + device_only
  sm = messaging.SubMaster(native_inputs + unchecked, poll='modelV2',
                           ignore_alive=unchecked, ignore_valid=unchecked, ignore_avg_freq=unchecked)
  if icbm_planner:
    sm = IcbmSubMaster(sm)
  # one slcCruiseEvent stream feeds SLC and the wheel coast port (wheelAction); no second subscription
  cruise_sock = messaging.sub_sock('slcCruiseEvent', conflate=False) if optional or wheel is not None else None
  action_sock = messaging.sub_sock('slcAction', conflate=False) if optional else None
  pending_actions, pending_cruise = deque(maxlen=64), deque(maxlen=64)
  drive_start_ns = 0

  while True:
    if slc is not None and not replay:
      slc.refresh(time.monotonic_ns(), pending_actions=pending_actions, pending_cruise=pending_cruise)
    sm.update()
    if sm.updated['modelV2']:
      now_ns = int(sm.logMonoTime['modelV2']) if replay else time.monotonic_ns()
      if downhill_available and now_ns >= downhill_next_ns:
        downhill_next_ns = now_ns + 1_000_000_000
        longitudinal_planner.downhill_surplus_mps = read_surplus(params)
      drive_id = (int(sm['deviceState'].startedMonoTime) if unchecked and sm.valid['deviceState'] and sm.alive['deviceState'] and
                  0 < sm.logMonoTime['deviceState'] <= now_ns else 0)
      drive_changed = drive_id > 0 and drive_start_ns > 0 and drive_id != drive_start_ns

      if slc is not None or wheel is not None:
        if slc is not None and replay:
          slc.refresh(now_ns, pending_actions=pending_actions, pending_cruise=pending_cruise)
        for event in receive_slc_events(cruise_sock):
          if event.valid:
            kind = str(event.slcCruiseEvent.kind)
            if slc is not None and kind in SLC_CRUISE_EVENTS:
              pending_cruise.append(cruise_event_from_message(event))
            elif wheel is not None and kind == 'wheelAction':
              wheel.offer(event)
        for event in receive_slc_events(action_sock) if action_sock is not None else ():
          if event.valid:
            kind = str(event.slcAction.kind)
            if slc is not None and kind in SLC_ACTIONS:
              pending_actions.append(action_from_message(event))

      output = slc.step(sm, now_ns, pending_actions, pending_cruise, drive_changed=drive_changed) if slc is not None else None
      ceiling = output.result.ceiling if output is not None else None
      status = output.message if output is not None else None
      stop_plan = stop_room = None
      if force_stop is not None:
        stop_clocks = None if replay else paired_clocks_ns()
        stop_plan, stop_room = force_stop.sample(sm, stop_clocks, drive_id, get_T_FOLLOW(sm['selfdriveState'].personality),
                                                 receive_clock=time.monotonic_ns, log=cloudlog.event)
      wheel_coast = wheel.sample(sm, now_ns, drive_id) if wheel is not None else None
      lane_change_policy = lane_gap.sample(now_ns) if lane_gap is not None else None
      longitudinal_planner.update(sm, cruise_ceiling=ceiling, stop_plan=stop_plan, stop_room=stop_room,
                                  now_ns=now_ns, drive_id=drive_id, wheel_coast=wheel_coast, lane_change_policy=lane_change_policy)
      if status is not None:
        pm.send('slcState', status)
      drive_start_ns = drive_id or drive_start_ns
      longitudinal_planner.publish(sm, pm, starpilot_plan=(drive_id, force_stop_distance_braking) if force_stop is not None else None)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks(native_inputs)
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
