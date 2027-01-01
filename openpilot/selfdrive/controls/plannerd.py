#!/usr/bin/env python3
from openpilot.cereal import custom
from opendbc.car.structs import car
from opendbc.car.honda import pbm_long
from opendbc.car.honda.values import HondaFlags
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging


def make_longitudinal_planner(CP, CP_SP):
  if pbm_long.zoompilot_enabled(CP):
    from openpilot.zoompilot.longitudinal_planner import LongitudinalPlanner as ZoompilotPlanner
    return ZoompilotPlanner(CP, CP_SP)
  if pbm_long.enabled(CP):
    from openpilot.nrdr.features.longitudinal.policy import mvl_longitudinal_enabled
    if mvl_longitudinal_enabled(CP):
      from openpilot.nrdr.features.longitudinal.mvl_planner import MvlLongitudinalPlanner
      return MvlLongitudinalPlanner(CP, CP_SP)
    from openpilot.nrdr.features.longitudinal.planner import LongitudinalPlanner as NrdrPlanner
    return NrdrPlanner(CP, CP_SP)
  return LongitudinalPlanner(CP, CP_SP, staging_assist=pbm_long.eligible(CP))


def main():
  config_realtime_process(6, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  cloudlog.info("plannerd is waiting for CarParamsSP")
  CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
  cloudlog.info("plannerd got CarParamsSP")

  gps_location_service = get_gps_location_service(params)
  # Only Bosch-A turn-off coasting consumes raw tracks. radarState still carries health checks.
  radar = ['radarTracks'] if pbm_long.enabled(CP) and not CP.radarUnavailable and not CP.flags & HondaFlags.MVL_LONGITUDINAL else []
  ignore_services = radar + ["liveMapDataSP", "carStateSP", "selfdriveStateSP", gps_location_service]

  ldw = LaneDepartureWarning()
  longitudinal_planner = make_longitudinal_planner(CP, CP_SP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance', 'longitudinalPlanSP'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters',
                            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', gps_location_service] + radar,
                           poll='modelV2', ignore_alive=ignore_services, ignore_avg_freq=ignore_services, ignore_valid=ignore_services)

  while True:
    sm.update()
    longitudinal_planner.sla.update_buttons(sm['selfdriveStateSP'].buttonsReleaseToggle)
    if sm.updated['modelV2']:
      longitudinal_planner.update(sm)
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
