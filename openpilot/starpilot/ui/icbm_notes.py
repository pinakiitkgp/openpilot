"""Short "With ICBM:" notes for settings that reach the ICBM set-speed target (stock ACC keeps gas, brake and gap)."""

MARK = "With ICBM:"
_TARGET = "only shapes the set-speed target; stock ACC keeps its own following gap, gas and brake."
_NOTES = {
  "ForceStops": "slows the set speed toward the stop, only down to 25 mph / 40 km/h, and never stops the car; stock ACC does the braking. " +
                "Works on either planner.",
  "ForceStopDistanceOffset": "moves where the set speed is slowed toward, not where the car stops; the car is never stopped.",
  "UseStarPilotLongitudinalPlanner": "chooses which planner computes the set-speed target. Enhanced Stops works on either planner.",
  "LeadApproachBuffer": "lowers the set speed earlier when closing on a slower lead; stock ACC still sets the actual gap.",
  "FasterLeadTakeoff": "raises the set speed sooner when a lead pulls away; stock ACC still limits acceleration.",
  "ConvergeToSetSpeed": "lets the planned speed reach your set speed sooner; it never goes above your dash set speed.",
  "SetSpeedAssist": "applies only in Experimental mode and only moves the set-speed target.",
  "CoastDownhills": "stops the planner from braking for small downhill overspeed; the set speed sent never exceeds your dash set speed.",
  "CustomCruise": "a short press steps openpilot's max speed by this much, and ICBM then walks the dash set speed to it, " +
                  "never below 25 mph / 40 km/h. The dash itself moves by the stock 1 mph step meanwhile.",
  "CustomCruiseLong": "holding a cruise button steps openpilot's max speed by this much, and ICBM then walks the dash set speed to it, " +
                      "never below 25 mph / 40 km/h. The dash itself moves by the stock 5 mph step meanwhile.",
  "DownhillSpeedSurplus": "the surplus is only a planner limit; the dash set speed is never raised above your own.",
}
for _name in ("Aggressive", "Standard", "Relaxed"):
  for _suffix in ("Follow", "FollowHigh", "JerkAcceleration", "JerkDeceleration", "JerkSpeed", "JerkSpeedDecrease", "JerkDanger"):
    _NOTES[_name + _suffix] = _TARGET
  _NOTES[f"{_name}PersonalityBoostStrength"] = _TARGET


def icbm_note(key: str) -> str:
  note = _NOTES.get(key)
  return f"{MARK} {note}" if note else ""
