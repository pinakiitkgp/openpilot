from openpilot.cereal import log
from openpilot.selfdrive.ui.mici.layouts.settings import honda_long

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, BigMultiParamToggle
from openpilot.selfdrive.ui.sunnypilot.honda_angle import MODE_DESCRIPTION, MODE_KEY, OPTIONS, available, can_edit_angle
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.mici.layouts.settings.initial_cruise_speed import InitialCruiseSpeedButton

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants


class AngleValuePicker(NavScroller):
  def __init__(self, option, refresh):
    super().__init__()
    current = ui_state.params.get(option.key, return_default=True)

    def select(value):
      if can_edit_angle(ui_state, dynamic=option.dynamic):
        ui_state.params.put(option.key, value, block=True)
      self.dismiss(refresh)

    buttons = []
    for value in range(0, option.maximum + 1, option.step):
      btn = BigButton(option.label(value), "selected" if value == current else "")
      btn.set_enabled(lambda o=option: can_edit_angle(ui_state, dynamic=o.dynamic))
      btn.set_click_callback(lambda v=value: select(v))
      buttons.append(btn)
    self._scroller.add_widgets(buttons)


class HondaAngleLayout(NavScroller):
  def __init__(self):
    super().__init__()
    self.mode = BigParamControl("angle mode", MODE_KEY, description=MODE_DESCRIPTION)
    self.mode.set_enabled(lambda: can_edit_angle(ui_state))
    self.buttons = []
    for option in OPTIONS:
      btn = BigButton(option.title.lower(), scroll=True, description=option.description)
      btn.set_click_callback(lambda o=option: gui_app.push_widget(AngleValuePicker(o, self.refresh)))
      btn.set_enabled(lambda o=option: can_edit_angle(ui_state, dynamic=o.dynamic))
      self.buttons.append(btn)
    self._scroller.add_widgets([self.mode, *self.buttons])
    self.refresh()

  def refresh(self):
    self.mode.refresh()
    for btn, option in zip(self.buttons, OPTIONS, strict=True):
      btn.set_value(option.label(ui_state.params.get(option.key, return_default=True)))


class DrivingLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", ["aggressive", "standard", "relaxed"],
                                                   description="Standard is recommended.\n" +
                                                               "Aggressive follows closer, with firmer gas and braking.\n" +
                                                               "Relaxed follows at the same distance as Standard, with gentler acceleration.\n" +
                                                               "Use the steering wheel distance button on supported cars.")
    self._initial_cruise_speed = InitialCruiseSpeedButton()
    self._initial_cruise_speed.set_visible(lambda: ui_state.CP is not None and ui_state.has_longitudinal_control and not ui_state.CP.pcmCruise)
    ldw_toggle = BigParamControl("lane departure warnings", "IsLdwEnabled",
                                 description="Warn when you drift across a detected lane line.\n" +
                                             "Only above 31 mph (50 km/h), with no turn signal.")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM", description="Monitor the driver even when sunnypilot is not engaged.")
    enable_openpilot = BigParamControl("enable sunnypilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback,
                                       description="Enable to use sunnypilot driver assistance.\n" +
                                                   "Disable to use your car's stock driver assistance.")


    longitudinal = BigButton("Honda longitudinal", scroll=True, description=honda_long.DESCRIPTION)
    longitudinal.set_visible(lambda: honda_long.supported(ui_state.CP))
    longitudinal.set_enabled(honda_long.editable)
    longitudinal.set_click_callback(lambda: gui_app.push_widget(honda_long.HondaLongLayout()))

    angle = BigButton("Honda angle", description=MODE_DESCRIPTION)
    angle.set_visible(lambda: available(ui_state.CP))
    angle.set_enabled(lambda: can_edit_angle(ui_state, dynamic=True))
    angle.set_click_callback(lambda: gui_app.push_widget(HondaAngleLayout()))

    self._scroller.add_widgets([
      self._personality_toggle,
      angle,
      longitudinal,
      self._initial_cruise_speed,
      always_on_dm_toggle,
      ldw_toggle,
      enable_openpilot,
    ])

    # Toggle lists
    self._refresh_toggles = (
      ("IsLdwEnabled", ldw_toggle),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("OpenpilotEnabledToggle", enable_openpilot),
    )

    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    always_on_dm_toggle.set_enabled(not ui_state.params.get_bool("AlwaysOnDMLock"))

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _update_state(self):
    super()._update_state()

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[personality])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    self._initial_cruise_speed.refresh()

    if ui_state.CP is not None:
      self._personality_toggle.set_visible(ui_state.has_longitudinal_control)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))
