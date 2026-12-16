"""The Honda safety word is shared: StarPilot's options are exact words, and our angle mode adds the angle bit (4096) with
its profile in bits 15:13 and 8. Those profile bits mean a profile only next to the angle bit (honda.h
honda_param_without_angle, angle_profiles.angle_param_mask, aol_policy.h), because StarPilot's own words use them on
their own: the radarless cluster's 8202 / 8203 (bit 13), the Odyssey TWN's 260 / 804 (bit 8).

So the contract is: no exact word StarPilot's code accepts may set the angle bit together with a profile bit. Their only
angle words are the Accord angle-loop ones (profile 0). A sync that adds such a word fails here, before a car reads it
as one of our profiles.
"""
from pathlib import Path
import re

import pytest

from opendbc.car.honda.meps.angle_profiles import ANGLE_PROFILE_HI_BIT, ANGLE_PROFILE_SHIFT, angle_param_mask
from opendbc.car.honda.stock_aol import BOSCH_WORDS, NIDEC_WORDS
from opendbc.car.honda.values import HondaSafetyFlags

ANGLE = int(HondaSafetyFlags.ANGLE)
PROFILE_BITS = (7 << ANGLE_PROFILE_SHIFT) | ANGLE_PROFILE_HI_BIT
ROOT = next(p for p in Path(__file__).resolve().parents if (p / 'opendbc_repo').is_dir())
SOURCES = (
  'opendbc_repo/opendbc/safety/modes/honda.h',
  'opendbc_repo/opendbc/safety/modes/honda_stock_aol.h',
  'openpilot/starpilot/car/honda/aol_policy.h',
)
# `param == 8202U`, `param_raw == (8192U | 10U)`: every exact word a C source compares the Honda param with
WORD = re.compile(r'\bparam(?:_raw)?\s*==\s*(\(?\s*\d+U?(?:\s*\|\s*\d+U?)*\s*\)?)')


def c_words():
  words = {}
  for source in SOURCES:
    text = (ROOT / source).read_text()
    for match in WORD.finditer(text):
      value = 0
      for part in re.findall(r'\d+', match.group(1)):
        value |= int(part)
      words.setdefault(value, source)
  return words


def test_the_c_sources_still_compare_exact_words():
  words = c_words()
  # the parse found the lists it is meant to guard (a rename of `param` would otherwise pass this file silently)
  assert {10, 8202, 8203, 260, 804, 544, 4096} <= set(words)


@pytest.mark.parametrize('word', sorted(BOSCH_WORDS | NIDEC_WORDS | set(c_words())))
def test_no_starpilot_word_carries_a_profile_with_the_angle_bit(word):
  if word & ANGLE:
    assert not word & PROFILE_BITS, f'{word} sets the angle bit with profile bits: it would decode as an angle profile'
  else:
    assert angle_param_mask(word) == 0   # without the angle bit nothing is stripped: the exact checks see the whole word
