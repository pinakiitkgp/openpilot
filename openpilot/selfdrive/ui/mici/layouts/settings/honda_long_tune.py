"""Comma four editor for the selected controller's next-drive tuning snapshot."""
from dataclasses import dataclass
from pathlib import Path

from opendbc.car.honda.pbm_long import Mode
from openpilot.nrdr.features.longitudinal.long_tune import NRDR_LONG_TUNE_PATH, PERSONALITIES
from openpilot.nrdr.features.longitudinal.pbm_tuning import DriveTune, TUNE_KEYS, import_tune, load_tune
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller


@dataclass(frozen=True)
class Field:
  title: str
  path: tuple
  low: float
  high: float
  step: float
  unit: str = ""
  default: float = 0.

  def value(self, data):
    for key in self.path:
      if isinstance(data, dict) and key not in data:
        return self.default
      data = data[key]
    return data

  def set(self, data, value):
    for key in self.path[:-1]:
      data = data.setdefault(key, {})
    data[self.path[-1]] = value

  def label(self, value):
    if self.path[-1] == "l2_enable":
      return "on" if value >= .5 else "off"
    return f"{value:g}{self.unit}"

  def choices(self):
    return {v: self.label(v) for i in range(round((self.high - self.low) / self.step) + 1)
            if (v := round(self.low + self.step * i, 4)) <= self.high}


def groups(mode, fork=False):
  result = {}
  for index, personality in enumerate(PERSONALITIES):
    base = (1.25, 1.45, 1.45 if fork else 1.75, 2.25)[index]
    weight = ((.5 if mode == Mode.MVL else .4), 1., 1., 1.5)[index]
    result[personality] = [
      Field(f"gap offset ({base:g} s base)", ("t_follow_offsets", personality), max(-.35, round(1.25 - base, 2)), .5, .05, " s"),
      Field("accel change weight", ("jerk_factors", personality, "a_change"), .2, 3., .1, default=weight),
      Field("jerk weight", ("jerk_factors", personality, "j_ego"), .2, 3., .1, default=weight),
    ]
  result["cruise acceleration"] = [
    Field(f"at {speed} m/s", ("a_cruise_max_scale", i), .5, 1.5, .05, "×") for i, speed in enumerate((0, 10, 25, 40))
  ]
  result["following"] = [
    Field("low speed jerk weight", ("low_speed_jerk_scale",), 1., 2., .1, "×"),
    Field("lead braking estimate", ("comfort_brake",), 2., 3., .1, " m/s²"),
    Field("base stop distance", ("stop_distance",), 6., 7.5, .1, " m"),
  ]
  result["stopping"] = [
    Field("stop threshold", ("v_ego_stopping",), .1, 1.5, .1, " m/s"),
    Field("stop acceleration", ("stop_accel",), -3.5, -1., .1, " m/s²"),
    Field("brake buildup", ("stopping_decel_rate",), .1, 2., .1, " m/s³"),
  ]
  if mode == Mode.BOSCH_A:
    result["following"].extend([
      Field("sustained brake limit", ("lead_consumption", "m3_b_eff_max"), 2.5, 4.5, .1, " m/s²"),
      Field("lead brake threshold", ("lead_consumption", "m3_alead_gate"), -2., -.3, .1, " m/s²"),
    ])
    result["adaptive hold"] = [
      Field("grade and gap hold", ("stopping", "l2_enable"), 0., 1., 1.),
      Field("rolling hold accel", ("stopping", "hold_accel"), -1., -.3, .05, " m/s²"),
      Field("hold threshold", ("stopping", "phase_switch_v"), .05, .5, .05, " m/s"),
      Field("proximity scale", ("stopping", "proximity_scale_m"), 2., 20., 1., " m"),
      Field("grade compensation", ("stopping", "pitch_margin"), 0., 2., .1, "×"),
    ]
  return result


class Choices(NavScroller):
  def __init__(self, choices, current, select, enabled):
    super().__init__()
    buttons = []
    for value, label in choices.items():
      button = BigButton(label, "selected" if current == value else "")
      button.set_enabled(enabled)
      button.set_click_callback(lambda v=value: self._choose(v, select, enabled))
      buttons.append(button)
    self._scroller.add_widgets(buttons)

  def _choose(self, value, select, enabled):
    if enabled():
      select(value)
    self.dismiss()


class TuneGroup(NavScroller):
  def __init__(self, mode, fields, enabled):
    super().__init__()
    self.mode, self.can_edit = mode, enabled
    self.fields = []
    for field in fields:
      button = BigButton(field.title, scroll=True)
      button.set_enabled(enabled)
      button.set_click_callback(lambda f=field: self.open_field(f))
      self.fields.append((field, button))
    self._scroller.add_widgets([button for _, button in self.fields])
    self.refresh()

  def refresh(self):
    data = load_tune(self.mode, ui_state.params).settings()
    for field, button in self.fields:
      button.set_value(field.label(field.value(data)))

  def open_field(self, field):
    def save(value):
      data = load_tune(self.mode, ui_state.params).settings()
      field.set(data, value)
      ui_state.params.put(TUNE_KEYS[self.mode], data, block=True)
      self.refresh()

    current = field.value(load_tune(self.mode, ui_state.params).settings())
    gui_app.push_widget(Choices(field.choices(), current, save, self.can_edit))


class AdvancedLongLayout(NavScroller):
  def __init__(self, mode, editable):
    super().__init__()
    self.mode = mode
    self.can_edit = lambda: editable() and ui_state.params.get("PbmLongMode", return_default=True) == mode
    buttons = []
    fork = mode == Mode.MVL and ui_state.params.get_bool("PbmMvlFork")
    for title, fields in groups(mode, fork).items():
      description = "Changes apply at the next start. Higher jerk weights penalize faster changes in acceleration."
      if fork and title == "cruise acceleration":
        description = "With MVL Boston, these multipliers apply only with ACC only or Econ override. Changes apply at the next start."
      button = BigButton(title, description=description)
      button.set_click_callback(lambda f=fields: gui_app.push_widget(TuneGroup(mode, f, self.can_edit)))
      buttons.append(button)
    path = Path(NRDR_LONG_TUNE_PATH)
    if path.is_file():
      button = BigButton("import NRDR tune", description="Replace this mode’s advanced settings using /data/nrdr_long_tune.json.")
      button.set_click_callback(lambda: self.confirm(path))
      buttons.append(button)
    reset = BigButton("reset tuning", description="Restore only this mode’s advanced settings. Learned gas and wind values are kept.")
    reset.set_click_callback(lambda: self.confirm(None))
    buttons.append(reset)
    for button in buttons:
      button.set_enabled(self.can_edit)
    self._scroller.add_widgets(buttons)

  def confirm(self, path):
    data = DriveTune(self.mode).settings()
    if path is not None:
      try:
        data = import_tune(self.mode, path)
      except (OSError, ValueError, RecursionError):
        gui_app.push_widget(Choices({False: "invalid tune file"}, None, lambda _: None, self.can_edit))
        return

    def apply(confirmed):
      if confirmed:
        ui_state.params.put(TUNE_KEYS[self.mode], data, block=True)

    label = "import settings" if path is not None else "restore defaults"
    gui_app.push_widget(Choices({False: "cancel", True: label}, None, apply, self.can_edit))
