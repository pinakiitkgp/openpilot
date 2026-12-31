"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.sunnypilot.honda_angle import MODE_DESCRIPTION, MODE_KEY, OPTIONS, available, can_edit_angle
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.sunnypilot.widgets.list_view import option_item_sp, toggle_item_sp


class HondaSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.mode = toggle_item_sp("Honda Angle Mode", MODE_DESCRIPTION, param=MODE_KEY)
    self.items = [self.mode]
    for option in OPTIONS:
      self.items.append(option_item_sp(option.title, option.key, 0, option.maximum, option.description,
                                       value_change_step=option.step, label_callback=option.label, inline=True))

  def update_settings(self):
    supported = available(ui_state.CP)
    for item in self.items:
      item.set_visible(supported)
    self.mode.action_item.set_enabled(can_edit_angle(ui_state))
    for item, option in zip(self.items[1:], OPTIONS, strict=True):
      item.action_item.set_enabled(can_edit_angle(ui_state, dynamic=option.dynamic))
