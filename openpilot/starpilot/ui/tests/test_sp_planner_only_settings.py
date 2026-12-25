"""StarPilot-planner-only settings: grayed out with the note while the upstream planner is selected.

Runs on Windows with the existing shims (-p winstub_plugin); no raylib or UI layout imports,
only the pure presentation module and the plain dataclasses it acts on.
"""
import os
import tempfile
import unittest
from pathlib import Path

from openpilot.starpilot.longitudinal.sp_planner_only import (
  NOTE, PARTIAL_NOTE, SP_ONLY_BUTTON_ACTIONS, SP_ONLY_KEYS, SP_PARTIAL_KEYS,
  STOCK_ONLY_KEYS, STOCK_ONLY_NOTE, button_action_label, sp_planner_notes, starpilot_planner_selected,
)
from openpilot.starpilot.ui.feature_settings_state import FeatureRow, FeatureSettingsState

if not hasattr(os, "O_NONBLOCK"):  # Windows: read_saved builds its flag mask from this constant
  os.O_NONBLOCK = 0


class Params:
  def __init__(self, root):
    self.root = Path(root)
    (self.root / 'd').mkdir()

  def get_param_path(self, key):
    return str(self.root / 'd' / key)


def row(key, available=True, reason=""):
  return FeatureRow(key, key, "On", source=b"1", choices=("Off", "On"), available=available, reason=reason)


class TestSpPlannerOnlySettings(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    self.params = Params(temporary.name)
    self.path = Path(self.params.get_param_path('UseStarPilotLongitudinalPlanner'))

  def test_planner_selected_for_unset_off_and_on(self):
    self.assertTrue(starpilot_planner_selected(self.params))  # unset -> the default planner
    self.path.write_bytes(b'0')
    self.assertFalse(starpilot_planner_selected(self.params))
    self.path.write_bytes(b'1')
    self.assertTrue(starpilot_planner_selected(self.params))
    self.path.unlink()
    self.path.mkdir()  # not a regular file: unreadable -> the default planner
    self.assertTrue(starpilot_planner_selected(self.params))

  def test_post_pass_greys_sp_only_rows_only(self):
    state = FeatureSettingsState('profiles', 'Long Planner', '',
                                 (row('LeadApproachBuffer'), row('ForceStops'), row('SetSpeedAssist'),
                                  row('FasterLeadTakeoff', reason='Improves launches.'), row('')), parked=True)
    self.assertEqual(sp_planner_notes(state.rows, True), state.rows)  # StarPilot planner: unchanged
    self.path.write_bytes(b'0')
    out = {r.key: r for r in sp_planner_notes(state.rows, starpilot_planner_selected(self.params))}
    self.assertFalse(out['LeadApproachBuffer'].available)
    self.assertEqual(out['LeadApproachBuffer'].reason, NOTE)
    self.assertTrue(out['ForceStops'].available)
    self.assertEqual(out['ForceStops'].reason, '')
    self.assertTrue(out['SetSpeedAssist'].available)
    self.assertTrue(out['FasterLeadTakeoff'].available)
    self.assertEqual(out['FasterLeadTakeoff'].reason, 'Improves launches. ' + PARTIAL_NOTE)
    self.assertEqual(out[''], row(''))
    # idempotent: the nested traffic/personality snapshots re-run the pass on already-passed rows
    self.assertEqual(sp_planner_notes(list(out.values()), False), list(out.values()))

  def test_post_pass_partial_note_without_existing_reason(self):
    out = sp_planner_notes([row('FasterLeadTakeoff', reason='')], False)
    self.assertTrue(out[0].available)
    self.assertEqual(out[0].reason, PARTIAL_NOTE)

  def test_saved_values_and_sources_are_untouched(self):
    state = FeatureSettingsState('sounds', 'Sounds & Alerts', '',
                                 (row('GreenLightAlert'), row('LeadDepartingAlert')), parked=True)
    out = tuple(sp_planner_notes(state.rows, False))
    for original, changed in zip(state.rows, out, strict=True):
      self.assertEqual(changed.value, original.value)
      self.assertEqual(changed.source, original.source)
      self.assertEqual(changed.choices, original.choices)
      self.assertEqual(changed.default_value, original.default_value)

  def test_button_action_labels_map_by_number(self):
    for code in SP_ONLY_BUTTON_ACTIONS:
      self.assertEqual(button_action_label('Action', code, True), 'Action')
      self.assertEqual(button_action_label('Action', code, False), 'Action (StarPilot planner)')
    self.assertEqual(button_action_label('Off', 0, False), 'Off')
    self.assertEqual(button_action_label('Toggle AOL', 9, False), 'Toggle AOL')
    self.assertEqual(button_action_label('Adopt speed limit', 10, False), 'Adopt speed limit')
    self.assertEqual(SP_ONLY_BUTTON_ACTIONS, frozenset({6, 7}))
    for code in (2, 14):  # Force coast, Pulse and glide: upstream/wheel_coast_port.py
      self.assertEqual(button_action_label('Action', code, False), 'Action')

  def test_key_lists_cover_the_verified_settings(self):
    self.assertIn('FasterLeadTakeoff', SP_PARTIAL_KEYS)
    self.assertNotIn('FasterLeadTakeoff', SP_ONLY_KEYS)
    for key in ('ConvergeToSetSpeed', 'GentleCurveSlowdown', 'CustomPersonalities', 'LongitudinalPersonalityProfiles',
                'LeadApproachBuffer', 'CurveSpeedController', 'CurveSpeedControllerNoLead', 'CurveComfortFloor',
                'GreenLightAlert', 'LeadDepartingAlert', 'AggressivePersonalityBoost', 'TrafficPersonalityBoost',
                'RelaxedPersonalityBoostStrength', 'AggressivePersonalityBoostStrength', 'StandardFollow',
                'RelaxedJerkSpeedDecrease', 'AggressiveJerkDanger'):
      self.assertIn(key, SP_ONLY_KEYS)
    for key in ('ForceStops', 'SetSpeedAssist', 'CoastDownhills', 'DownhillSpeedSurplus',
                'UseStarPilotLongitudinalPlanner', 'TrafficFollow', 'PulseGlideSpeedDelta',
                'lane_change:close_gap', 'lane_change:close_gap_seconds',
                'CurveBrakingAssist', 'CurveComfort', 'StockCurveSlowdown'):
      self.assertNotIn(key, SP_ONLY_KEYS)
    self.assertEqual(STOCK_ONLY_KEYS, frozenset({'CurveBrakingAssist', 'CurveComfort', 'StockCurveSlowdown'}))

  def test_post_pass_greys_stock_only_rows_on_starpilot_planner(self):
    rows = [row('CurveBrakingAssist'), row('CurveComfort'), row('StockCurveSlowdown'), row('CurveSpeedController')]
    on_sp = {r.key: r for r in sp_planner_notes(rows, True)}
    self.assertFalse(on_sp['CurveBrakingAssist'].available)
    self.assertEqual(on_sp['CurveBrakingAssist'].reason, STOCK_ONLY_NOTE)
    self.assertFalse(on_sp['CurveComfort'].available)
    self.assertEqual(on_sp['CurveComfort'].reason, STOCK_ONLY_NOTE)
    self.assertFalse(on_sp['StockCurveSlowdown'].available)
    self.assertEqual(on_sp['StockCurveSlowdown'].reason, STOCK_ONLY_NOTE)
    self.assertTrue(on_sp['CurveSpeedController'].available)
    on_stock = {r.key: r for r in sp_planner_notes(rows, False)}
    self.assertTrue(on_stock['CurveBrakingAssist'].available)
    self.assertTrue(on_stock['CurveComfort'].available)
    self.assertTrue(on_stock['StockCurveSlowdown'].available)
    self.assertFalse(on_stock['CurveSpeedController'].available)
    self.assertEqual(on_stock['CurveSpeedController'].reason, NOTE)


if __name__ == '__main__':
  unittest.main()
