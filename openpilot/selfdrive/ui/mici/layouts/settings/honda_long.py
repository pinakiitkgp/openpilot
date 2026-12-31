"""Offroad-only CR-V longitudinal settings. The car process snapshots them on startup."""
from opendbc.car.honda.pbm_long import Mode, supported
from openpilot.nrdr.features.longitudinal.pbm_tuning import ADAPTIVE_KEYS, ADAPTIVE_RESET_KEYS, RESET_KEYS, TUNE_KEYS
from openpilot.selfdrive.ui.mici.layouts.settings.honda_long_tune import AdvancedLongLayout
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller


DESCRIPTION = ("Experimental CR-V controls. Changes apply next start. Factory ACC stays in charge unless you separately " +
               "enable Alpha Long, which disables Honda emergency braking.")
MODES = {Mode.STAGING: "staging", Mode.STANDARD: "NRDR standard", Mode.MVL: "MVL", Mode.BOSCH_A: "Bosch-A"}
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
                  DESCRIPTION + " Standard uses vision. MVL learns gas response. Bosch-A requires radar.")
    radar = BigParamControl("receive radar", "PbmRadar", description=(
      "Read camera-side Bosch-A tracks with factory ACC, staging or MVL. With Alpha Long, NRDR standard always uses vision " +
      "and Bosch-A always requires radar. Missing frames may prevent engagement."))
    learn = BigParamControl("learn Standard factors", "PbmStandardLearn", description=(
      "Update Standard gas, wind and low-force compensation while driving. Off uses the last saved values. " +
      "The default calibration applies speed and grade compensation. Independent of MVL and Bosch-A."))
    learn.set_visible(lambda: ui_state.params.get("PbmLongMode", return_default=True) == Mode.STANDARD)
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
      boost.set_visible(lambda m=choice: selected_mode() == m and not ui_state.params.get_bool("PbmAccOnly"))
      boosts.append(boost)
      reset = BigParamControl(f"reset {MODES[choice]} learning", RESET_KEYS[choice], description=(
        "Discard only this controller’s saved calibration at its next start. Turn off before then to cancel."))
      reset.set_visible(lambda m=choice: selected_mode() == m and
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
      "Staging only. Use NRDR Set Speed Assist in place of Accel Boost to approach the cruise target. " +
      "This can reduce model slowdown. Requires openpilot longitudinal control."))
    staging_assist.set_visible(lambda: selected_mode() == Mode.STAGING)
    assist = BigParamControl("set speed assist", "ExperimentalModeSetSpeed", description=(
      "Nudge model acceleration toward the cruise target. This can reduce model slowdown. Requires model braking."))
    curve = BigParamControl("NRDR curve speed", "PbmCurve", description=(
      "Use NRDR curve slowdown with model braking. Smart Cruise Control vision takes priority."))
    gap = picker("extra stopped gap", "PbmStandstillGapCm", GAPS, "Extra distance behind a stopped lead. The actual gap can vary.")
    scale = picker("cruise calibration", "PbmCruiseScale", SCALES,
                   "Adjust the requested cruise speed. Above 100% can exceed the displayed set speed. Default is 100%.")
    buttons = [mode, radar, learn, *adaptive, econ, acc, staging_assist, assist, *boosts, curve, gap, scale, advanced, *resets]
    for button in buttons:
      button.set_enabled(editable)
    for button in (econ, acc):
      button.set_visible(lambda: ui_state.params.get("PbmLongMode", return_default=True) != Mode.STAGING)
    for button in (gap, scale):
      button.set_visible(self.standard_or_bosch)
    curve.set_visible(lambda: self.standard_or_bosch() and not ui_state.params.get_bool("PbmAccOnly"))
    assist.set_visible(lambda: selected_mode() != Mode.STAGING and not ui_state.params.get_bool("PbmAccOnly"))
    self._scroller.add_widgets(buttons)
    self.refresh()

  @staticmethod
  def standard_or_bosch():
    return ui_state.params.get("PbmLongMode", return_default=True) in (Mode.STANDARD, Mode.BOSCH_A)

  def refresh(self):
    for button, key, choices in self.pickers:
      button.set_value(choices.get(ui_state.params.get(key, return_default=True), "default"))
