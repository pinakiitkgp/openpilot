"""Offroad-only CR-V longitudinal settings. The car process snapshots them on startup."""
from opendbc.car.honda.pbm_long import Mode, supported
from openpilot.nrdr.features.longitudinal.pbm_tuning import ADAPTIVE_KEYS, ADAPTIVE_RESET_KEYS, RESET_KEYS, TUNE_KEYS
from openpilot.nrdr.features.radar.xcp import KEYS as XCP_KEYS
from openpilot.selfdrive.ui.mici.layouts.settings.honda_long_tune import AdvancedLongLayout
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib import curve_braking_assist_preferences as cba
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller


DESCRIPTION = ("Experimental CR-V controls. Changes apply next start. Factory ACC stays in charge unless you separately " +
               "enable Alpha Long, which disables Honda emergency braking.")
MODES = {Mode.STAGING: "staging", Mode.STANDARD: "NRDR standard", Mode.MVL: "MVL", Mode.BOSCH_A: "Bosch-A", Mode.ZOOMPILOT: "Zoompilot"}
NRDR_MODES = (Mode.STANDARD, Mode.MVL, Mode.BOSCH_A)
GAPS = {cm: f"+{cm / 100:g} m" for cm in range(0, 501, 50)}
SCALES = {pct: f"{pct}%" for pct in range(95, 106)}


def editable():
  return supported(ui_state.CP) and ui_state.is_offroad() and not ui_state.engaged


def selected_mode():
  return ui_state.params.get("PbmLongMode", return_default=True)


class LongPicker(NavScroller):
  def __init__(self, key, choices, refresh):
    super().__init__()
    current = ui_state.params.get(key, return_default=True)

    def select(value):
      if editable():
        ui_state.params.put(key, int(value), block=True)
      self.dismiss(refresh)

    buttons = []
    for value, label in choices.items():
      button = BigButton(label, "selected" if value == current else "")
      button.set_enabled(editable)
      button.set_click_callback(lambda v=value: select(v))
      buttons.append(button)
    self._scroller.add_widgets(buttons)


class HondaLongLayout(NavScroller):
  def __init__(self):
    super().__init__()
    self.pickers = []

    def picker(title, key, choices, description):
      button = BigButton(title, scroll=True, description=description)
      button.set_click_callback(lambda: gui_app.push_widget(LongPicker(key, choices, self.refresh)))
      self.pickers.append((button, key, choices))
      return button

    mode = picker("controller", "PbmLongMode", MODES,
                  DESCRIPTION + " Zoompilot uses its own planner and Honda actuation. Bosch-A requires radar.")
    radar = BigParamControl("receive radar", "PbmRadar", description=(
      "Read camera-side Bosch-A tracks with factory ACC, staging, Zoompilot or MVL. With Alpha Long, NRDR standard always uses vision " +
      "and Bosch-A always requires radar. Missing frames may prevent engagement."))
    telemetry = []
    for choice, key in XCP_KEYS.items():
      assist = BigParamControl("XCP radar assist", key, description=(
        f"Experimental for {MODES[choice]}. Requires Alpha Long, a separate authorized xcpRadar feed and " +
        ("Bosch-A tracks. " if choice == Mode.BOSCH_A else "Receive radar. ") +
        "Without a valid feed, normal lead selection continues. This switch does not unlock the radar."))
      assist.set_visible(lambda m=choice: selected_mode() == m)
      anchor = BigParamControl("XCP anchor only", key + "AnchorOnly", description=(
        "Beta. With live XCP data, restrict radar leads to confirmed tracks or brief holds. " +
        "Unconfirmed objects may fall back to vision."))
      points = BigParamControl("XCP radar points", key + "Points", description=(
        "Show camera objects in red, XCP objects in blue and matches in purple. Display only. " +
        "Dots disappear if telemetry expires."))
      for button in (anchor, points):
        button.set_visible(lambda m=choice, k=key: selected_mode() == m and ui_state.params.get_bool(k))
      telemetry.extend((assist, anchor, points))
    learn = BigParamControl("learn Standard factors", "PbmStandardLearn", description=(
      "Update Standard gas, wind and low-force compensation while driving. Off uses the last saved values. " +
      "The default calibration applies speed and grade compensation. Independent of MVL and Bosch-A."))
    learn.set_visible(lambda: ui_state.params.get("PbmLongMode", return_default=True) == Mode.STANDARD)
    fork = BigParamControl("MVL Boston planner", "PbmMvlFork", description=(
      "Use MVL Boston lead prediction, cruise and curve logic. Relaxed uses a 1.45 s base gap instead of 1.75 s. " +
      "Uses personality boost unless Set speed assist or ACC only is on. Off restores NRDR MVL."))
    centering = BigParamControl("MVL lane centering", "PbmMvlLaneCenter", description=(
      "Experimental steering correction using both lane lines. Independent of the Boston planner switch. " +
      "Blendful takes priority when running. The model may be steering around an obstacle."))
    for button in (fork, centering):
      button.set_visible(lambda: selected_mode() == Mode.MVL)
    offset = picker("lane offset", "PbmMvlOffsetCm",
                    {v: (f"{abs(v)} cm left" if v < 0 else f"{v} cm right" if v > 0 else "center") for v in range(-30, 31, 5)},
                    "Shift the lane target. The correction has an 8 cm deadband and tapers in narrow lanes.")
    authority = picker("model authority", "PbmMvlModelAuthority", {v: f"{v}%" for v in range(0, 101, 10)},
                       "Higher values give a confident model path more room to move away from lane center.")
    pause = picker("pause on signal", "PbmMvlPauseSignal", {1: "on", 0: "off"},
                   "Fade out centering when a turn signal is active. Lane changes always suspend centering.")
    for button in (offset, authority, pause):
      button.set_visible(lambda: selected_mode() == Mode.MVL and ui_state.params.get_bool("PbmMvlLaneCenter"))
    reset_fork = BigParamControl("reset Boston learning", "PbmResetMvlFork", description=(
      "Discard the Boston gas, wind and offset calibration on its next start. PBM adaptive gas has its own reset."))
    reset_fork.set_visible(lambda: selected_mode() == Mode.MVL and ui_state.params.get_bool("PbmMvlFork")
                           and not ui_state.params.get_bool("PbmMvlAdaptive"))
    adaptive, boosts, resets = [], [], []
    for choice, key in ADAPTIVE_KEYS.items():
      toggle = BigParamControl("PBM adaptive gas", key, description=(
        f"Experimental. Replace {MODES[choice]} gas learning next start. Account for throttle delay and learn persistent " +
        "errors during steady driving. Separate calibration. Turn off to return to the original learner."))
      toggle.set_visible(lambda m=choice: selected_mode() == m)
      adaptive.append(toggle)
      reset = BigParamControl("reset adaptive gas", ADAPTIVE_RESET_KEYS[choice], description=(
        f"Discard only the {MODES[choice]} adaptive calibration at its next adaptive start. Turn off before then to cancel."))
      reset.set_visible(lambda m=choice: selected_mode() == m and ui_state.params.get_bool(ADAPTIVE_KEYS[m]))
      resets.append(reset)
    for choice, key in ((Mode.STANDARD, "PbmStandardBoost"), (Mode.MVL, "PbmMvlBoost"), (Mode.BOSCH_A, "PbmBoschBoost")):
      boost = BigParamControl(f"{MODES[choice]} accel boost", key, description=(
        "Use sunnypilot’s personality-based boost. Set speed assist takes priority. " +
        ("When off, MVL uses its pedal-override boost." if choice == Mode.MVL else "Off by default.")))
      boost.set_visible(lambda m=choice: selected_mode() == m and not ui_state.params.get_bool("PbmAccOnly")
                        and (m != Mode.MVL or not ui_state.params.get_bool("PbmMvlFork")))
      boosts.append(boost)
      reset = BigParamControl(f"reset {MODES[choice]} learning", RESET_KEYS[choice], description=(
        "Discard only this controller’s saved calibration at its next start. Turn off before then to cancel."))
      reset.set_visible(lambda m=choice: selected_mode() == m and
                        (m != Mode.MVL or not ui_state.params.get_bool("PbmMvlFork")) and
                        (m not in ADAPTIVE_KEYS or not ui_state.params.get_bool(ADAPTIVE_KEYS[m])))
      resets.append(reset)
    advanced = BigButton("advanced tuning", description=(
      "Edit this controller’s following, acceleration, jerk and stop settings for the next start."))
    advanced.set_visible(lambda: selected_mode() in TUNE_KEYS)
    advanced.set_click_callback(lambda: gui_app.push_widget(AdvancedLongLayout(selected_mode(), editable)))
    econ = BigParamControl("Econ override", "PbmEcon", description=(
      "Use the fourth NRDR following and acceleration profile in place of the driving personality, including steering wheel selections."))
    acc = BigParamControl("ACC only", "PbmAccOnly", description=(
      "Excludes the driving model’s acceleration and stop requests. You must brake for traffic lights and stop signs. " +
      "Vehicle following still uses camera detections."))
    staging_assist = BigParamControl("set speed assist", "PbmStagingSetSpeedAssist", description=(
      "On by default in Staging. Use Zoompilot Set Speed Assist in place of Accel Boost to approach the cruise target. " +
      "This can reduce model slowdown. Requires openpilot longitudinal control."))
    staging_assist.set_visible(lambda: selected_mode() == Mode.STAGING)
    curve_assist = BigParamControl("curve braking assist", cba.KEY, description=(
      "Off by default. On confirmed curves, use the model's braking and add more only when needed for the comfort target. " +
      "Replaces stock curve slowdown once a curve is confirmed. Requires openpilot longitudinal control."))
    comfort = picker("curve comfort", cba.COMFORT_KEY,
                     {i: f"{i / 10:.1f} m/s²" for i in range(cba.COMFORT_MIN_TENTHS, cba.COMFORT_MAX_TENTHS + 1)},
                     "Target lateral acceleration for Curve Braking Assist. Lower values ask for slower turns. Default is 2.5 m/s².")
    stock_curve = BigParamControl("stock curve slowdown", cba.STOCK_CURVE_SLOWDOWN_KEY, description=(
      "On by default. Allow the stock curve offset when Curve Braking Assist is off or has not confirmed a curve. " +
      "Smart Cruise Control vision already replaces this offset."))
    for button in (curve_assist, stock_curve):
      button.set_visible(lambda: selected_mode() == Mode.STAGING)
    comfort.set_visible(lambda: selected_mode() == Mode.STAGING and ui_state.params.get_bool(cba.KEY))
    zoom_assist = BigParamControl("set speed assist", "PbmZoompilotSetSpeedAssist", description=(
      "On by default in Zoompilot. Uses the upstream approach and launch settings. Can reduce model slowdown. " +
      "Off restores Accel Boost. Independent of Staging and NRDR."))
    zoom_profile = picker("curve speed", "CurveSpeedProfile", {0: "gentle", 1: "normal", 2: "sporty"},
                          "Zoompilot curve speed for Vision and Map Smart Cruise Control when enabled. Normal is the default.")
    for button in (zoom_assist, zoom_profile):
      button.set_visible(lambda: selected_mode() == Mode.ZOOMPILOT)
    assist = BigParamControl("set speed assist", "ExperimentalModeSetSpeed", description=(
      "Use Zoompilot Set Speed Assist to approach the cruise target. This can reduce model slowdown. Requires model braking."))
    curve = BigParamControl("NRDR curve speed", "PbmCurve", description=(
      "Use NRDR curve slowdown with model braking. Smart Cruise Control vision takes priority."))
    gap = picker("extra stopped gap", "PbmStandstillGapCm", GAPS, "Extra distance behind a stopped lead. The actual gap can vary.")
    scale = picker("cruise calibration", "PbmCruiseScale", SCALES,
                   "Adjust the requested cruise speed. Above 100% can exceed the displayed set speed. Default is 100%.")
    buttons = [mode, radar, *telemetry, fork, centering, offset, authority, pause, learn, *adaptive, econ, acc, staging_assist,
               curve_assist, comfort, stock_curve, zoom_assist, zoom_profile, assist, *boosts, curve, gap, scale, advanced, reset_fork, *resets]
    for button in buttons:
      button.set_enabled(editable)
    for button in (econ, acc):
      button.set_visible(lambda: selected_mode() in NRDR_MODES)
    for button in (gap, scale):
      button.set_visible(self.standard_or_bosch)
    curve.set_visible(lambda: self.standard_or_bosch() and not ui_state.params.get_bool("PbmAccOnly"))
    assist.set_visible(lambda: selected_mode() in NRDR_MODES and not ui_state.params.get_bool("PbmAccOnly"))
    self._scroller.add_widgets(buttons)
    self.refresh()

  @staticmethod
  def standard_or_bosch():
    return ui_state.params.get("PbmLongMode", return_default=True) in (Mode.STANDARD, Mode.BOSCH_A)

  def refresh(self):
    for button, key, choices in self.pickers:
      button.set_value(choices.get(ui_state.params.get(key, return_default=True), "default"))
