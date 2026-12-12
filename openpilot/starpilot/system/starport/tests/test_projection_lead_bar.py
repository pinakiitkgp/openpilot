"""The car screen draws the upstream straight white lead bar (static source check; no raylib needed)."""

import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class TestProjectionLeadBar(unittest.TestCase):
  def test_lead_is_white_bar_not_orange_chevron(self):
    source = (ROOT / 'projection_onroad.py').read_text()
    self.assertIn('model_renderer.lead_bar = True', source)
    self.assertNotIn('lead_chevron_color = native.rl.Color', source)
    self.assertIn('LEAD_PILL_PLACEMENT', source)
    self.assertIn('def _draw_lead_pill', source)


if __name__ == '__main__':
  unittest.main()
