"""Confirmation text for parked vehicle preferences."""

VEHICLE_BOOL_KEYS = frozenset(("AlphaLongitudinalEnabled", "SubaruAvhStartup", "SubaruStopStartOff", "SubaruSNG", "SubaruRedneckCruise",
                              "GMPedalLongitudinal", "DisableOpenpilotLongitudinal", "LongPitch", "VoltSNG", "SNGHack", "GMAutoHold", "VoltOnePedalMode",
                              "TeslaCoopSteering", "TeslaAOLScreenTap", "TeslaAOLDisengageOnBrake",
                              "RemoteStartBootsComma", "HKGRemoteStartBootsComma", "IgnoreIgnitionLine", "TeslaWakeOnCAN",
                              "HondaBcanTurnSignals", "HondaAngleUndersteerCorrection", "HondaBoschLaunchTune", "HondaBoschCoast"))


def confirmation_question(request):
  if request.value not in ("On", "Off"):
    raise ValueError("Unsupported vehicle preference value")
  verb = "Enable" if request.value == "On" else "Disable"
  from openpilot.starpilot.ui.panda_wake_feature import LABELS
  if request.key in LABELS:
    return f"{verb} {LABELS[request.key][0].lower()}? This changes Panda firmware after the next device restart."
  if request.key == "AlphaLongitudinalEnabled":
    return (f"{verb} Alpha Longitudinal after the next startup? StarPilot will request speed control instead of factory ACC. " +
            "Automatic Emergency Braking may be disabled; exact startup checks still apply.")
  if request.key == "GMPedalLongitudinal":
    return (f"{verb} Pedal Speed Control after the next startup? " +
            "A compatible connected interceptor must be detected before StarPilot can control it.")
  if request.key == "DisableOpenpilotLongitudinal":
    verb = "Turn off" if request.value == "On" else "Turn on"
    return f"{verb} StarPilot speed control after the next startup? Steering stays unchanged."
  if request.key == "SubaruAvhStartup":
    return f"{verb} AVH ON at the next startup? A bounded request runs once in Park with the engine running."
  if request.key == "SubaruStopStartOff":
    return f"{verb} Stop/Start OFF at the next startup? A bounded request runs once while stationary in Park or Neutral."
  if request.key == "SubaruSNG":
    return f"{verb} Subaru stop-and-go assistance after the next startup? Factory ACC retains speed control."
  if request.key == "SubaruRedneckCruise":
    return f"{verb} software cruise after the next startup? Stock ACC keeps pedal control."
  if request.key == "SNGHack":
    return f"{verb} Toyota stop-and-go assistance after the next startup?"
  if request.key == "VoltSNG":
    return f"{verb} Volt stop-and-go assistance after the next startup?"
  if request.key == "GMAutoHold":
    from opendbc.car.gm.values import CAR
    release = "gas" if request.vehicle_fingerprint == CAR.BUICK_LACROSSE else "gas or regen paddle"
    return f"{verb} Automatic Brake Hold after the next startup? Press the {release} to release a hold."
  if request.key == "VoltOnePedalMode":
    return f"{verb} Volt one-pedal driving after the next startup? Lifting off the accelerator can apply the brakes with cruise disengaged and cruise main on."
  if request.key == "LongPitch":
    return f"{verb} compensation for road grade? This refreshes during the drive."
  if request.key == "TeslaCoopSteering":
    return f"{verb} Tesla cooperative steering after the next startup? Light steering input adjusts the assisted steering angle within its limits."
  if request.key == "TeslaAOLScreenTap":
    return f"{verb} three-finger screen taps for Always On Lateral after the next startup? Cruise control stays independent."
  if request.key == "TeslaAOLDisengageOnBrake":
    return f"{verb} disarming Always On Lateral with the brake after the next startup? This applies with either Tesla harness."
  if request.key == "HondaBcanTurnSignals":
    return f"{verb} B-CAN turn signals? The body BCM holds the lamp for the lane change and cancels it after. This refreshes during the drive."
  if request.key == "HondaAngleUndersteerCorrection":
    return (f"{verb} understeer correction above 300° after the next startup? " +
            "Only needed if the car turns less than openpilot asks in tight turns; racks differ.")
  if request.key == "HondaBoschLaunchTune":
    return (f"{verb} the smoother launch after the next startup? " +
            "The gas no longer builds up while the car is still held at a stop.")
  if request.key == "HondaBoschCoast":
    return (f"{verb} coasting before braking after the next startup? The car coasts with the gas off before it uses the brakes, " +
            "with a buffer so it does not flip between gas and coasting. Experimental: tested only in replay.")
  raise ValueError("Unsupported vehicle preference")
