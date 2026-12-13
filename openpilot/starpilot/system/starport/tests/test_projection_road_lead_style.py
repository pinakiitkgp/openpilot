"""The car screen draws the rainbow path and the upstream straight white lead bar (static source checks; no raylib needed)."""

import ast
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def literal(path, name):
  for node in ast.parse((ROOT / path).read_text()).body:
    if isinstance(node, ast.Assign) and any(getattr(t, 'id', None) == name for t in node.targets):
      return ast.literal_eval(node.value)
  raise AssertionError(name)


class TestProjectionRoadLeadStyle(unittest.TestCase):
  def test_road_is_rainbow_not_orange(self):
    self.assertEqual(literal('projection_theme.py', 'ROAD_STYLE'), {'pathMode': 'rainbow'})

  def test_lead_is_white_bar_not_orange_chevron(self):
    source = (ROOT / 'projection_onroad.py').read_text()
    self.assertIn('model_renderer.lead_bar = True', source)
    self.assertNotIn('lead_chevron_color = native.rl.Color', source)


if __name__ == '__main__':
  unittest.main()
