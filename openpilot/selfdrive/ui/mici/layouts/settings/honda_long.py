"""Offroad-only CR-V longitudinal settings. The car process snapshots them on startup."""
from opendbc.car.honda.pbm_long import Mode, supported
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
    boost = BigParamControl("Standard accel boost", "PbmStandardBoost", description=(
      "Allow a small personality-based increase in model acceleration. Off by default. Set speed assist takes priority."))
    boost.set_visible(lambda: ui_state.params.get("PbmLongMode", return_default=True) == Mode.STANDARD and
                      not ui_state.params.get_bool("PbmAccOnly"))
    econ = BigParamControl("Econ override", "PbmEcon", description=(
      "Use the fourth NRDR following and acceleration profile in place of the driving personality, including steering wheel selections."))
    acc = BigParamControl("ACC only", "PbmAccOnly", description=(
      "Excludes the driving model’s acceleration and stop requests. You must brake for traffic lights and stop signs. " +
      "Vehicle following still uses camera detections."))
    assist = BigParamControl("set speed assist", "ExperimentalModeSetSpeed", description=(
      "Nudge model acceleration toward the cruise target. This can reduce model slowdown. Requires model braking."))
    curve = BigParamControl("NRDR curve speed", "PbmCurve", description=(
      "Use NRDR curve slowdown with model braking. Smart Cruise Control vision takes priority."))
    gap = picker("extra stopped gap", "PbmStandstillGapCm", GAPS, "Extra distance behind a stopped lead. The actual gap can vary.")
    scale = picker("cruise calibration", "PbmCruiseScale", SCALES,
                   "Adjust the requested cruise speed. Above 100% can exceed the displayed set speed. Default is 100%.")
    for button in (mode, radar, learn, econ, acc, assist, boost, curve, gap, scale):
      button.set_enabled(editable)
    for button in (econ, acc):
      button.set_visible(lambda: ui_state.params.get("PbmLongMode", return_default=True) != Mode.STAGING)
    for button in (gap, scale):
      button.set_visible(self.standard_or_bosch)
    for button in (curve, assist):
      button.set_visible(lambda: self.standard_or_bosch() and not ui_state.params.get_bool("PbmAccOnly"))
    self._scroller.add_widgets([mode, radar, learn, econ, acc, assist, boost, curve, gap, scale])
    self.refresh()

  @staticmethod
  def standard_or_bosch():
    return ui_state.params.get("PbmLongMode", return_default=True) in (Mode.STANDARD, Mode.BOSCH_A)

  def refresh(self):
    for button, key, choices in self.pickers:
      button.set_value(choices.get(ui_state.params.get(key, return_default=True), "default"))
