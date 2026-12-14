import numpy as np

from tools.honda_fuel import fuel_mpg


def seg(counts):
  return {'c324': (np.arange(len(counts), dtype=np.float64), np.array(counts, dtype=np.int32))}


def test_plain_increase():
  assert fuel_mpg.route_counts([seg([0, 5, 5, 9])]) == (9, 0, 9)


def test_wrap_uses_modular_delta():
  total, n, _ = fuel_mpg.route_counts([seg([65520, 65530, 3])])
  assert (total, n) == (10 + 9, 1)  # 65530 -> 3 is +9, not +3


def test_reset_to_zero_adds_nothing():
  total, n, _ = fuel_mpg.route_counts([seg([100, 150, 0, 20])])
  assert (total, n) == (50 + 0 + 20, 1)


def test_jump_above_max_step_is_clamped():
  total, n, _ = fuel_mpg.route_counts([seg([0, 10, 10 + fuel_mpg.MAX_STEP + 1, 10 + fuel_mpg.MAX_STEP + 6])])
  assert (total, n) == (10 + 5, 0)


def test_seam_between_segments_is_counted():
  total, _, _ = fuel_mpg.route_counts([seg([0, 4]), seg([9, 12])])
  assert total == 12  # 4 -> 9 across the seam counts
  total, n, _ = fuel_mpg.route_counts([seg([65530, 65535]), seg([2, 4])])
  assert (total, n) == (5 + 3 + 2, 1)  # wrap across the seam


def test_rpm0_counts():
  s = seg([0, 5, 8])
  s['rpm_at'] = np.array([800, 0, 800], dtype=np.int32)
  assert fuel_mpg.route_counts([s]) == (8, 0, 5)


def _write(cache, route, n, counts):
  import pickle
  s = seg(counts)
  s['dist_km'] = 2.0
  with open(f'{cache}/{route}_{n}.pkl', 'wb') as f:
    pickle.dump(s, f)


def _run(monkeypatch, cache, *extra):
  monkeypatch.setattr('sys.argv', ['fuel_mpg', 'R', '--cache', str(cache), *extra])
  fuel_mpg.main()


def test_gap_refuses_unless_allowed(tmp_path, monkeypatch, capsys):
  import pytest
  _write(tmp_path, 'R', 0, [0, 100])
  _write(tmp_path, 'R', 2, [100, 200])
  with pytest.raises(SystemExit) as e:
    _run(monkeypatch, tmp_path)
  assert 'missing' in str(e.value) and '[1]' in str(e.value)
  _run(monkeypatch, tmp_path, '--allow-gaps')
  out = capsys.readouterr().out
  assert 'WARNING' in out and 'wraps/resets' in out


def test_contiguous_prints_mpg(tmp_path, monkeypatch, capsys):
  _write(tmp_path, 'R', 0, [0, 100])
  _write(tmp_path, 'R', 1, [100, 200])
  _run(monkeypatch, tmp_path)
  assert 'mpg' in capsys.readouterr().out


def test_corrupt_cache_file_is_named(tmp_path, monkeypatch):
  import pytest
  _write(tmp_path, 'R', 0, [0, 100])
  (tmp_path / 'R_1.pkl').write_bytes(b'garbage')
  with pytest.raises(SystemExit) as e:
    _run(monkeypatch, tmp_path)
  assert 'R_1.pkl' in str(e.value) and 'delete' in str(e.value)


def _msgs(k, size=3):
  """k fake capnp messages: 1 segment of `size` words, header 8 bytes."""
  one = (0).to_bytes(4, 'little') + size.to_bytes(4, 'little') + bytes(size * 8)
  return one * k


def test_truncated_tail_is_accepted_only_at_the_end():
  raw = _msgs(3)
  one = len(raw) // 3
  assert fuel_mpg.complete_prefix(raw) == (3 * one, 0)
  for cut in (1, 3, 6, 12, one - 1):  # inside a size word, header, body
    assert fuel_mpg.complete_prefix(raw[:-cut]) == (2 * one, one - cut)
  assert fuel_mpg.complete_prefix(raw[:2 * one] + raw[2 * one:2 * one + 2]) == (2 * one, 2)


def test_corrupt_framing_is_fatal():
  import pytest
  raw = _msgs(1) + (5000).to_bytes(4, 'little') + bytes(40) + _msgs(2)
  with pytest.raises(fuel_mpg.CorruptLog):
    fuel_mpg.complete_prefix(raw)
  huge = (0).to_bytes(4, 'little') + (1 << 30).to_bytes(4, 'little')
  with pytest.raises(fuel_mpg.CorruptLog):
    fuel_mpg.complete_prefix(_msgs(1) + huge)


def test_real_capnp_truncated_rlog_yields_all_complete_events():
  """Run in a subprocess: loading log.capnp twice in one process aborts (duplicate schema ids)."""
  import subprocess
  import sys
  code = f"""
import sys
sys.path.insert(0, {fuel_mpg.REPO!r})
import capnp
from tools.honda_fuel import fuel_mpg
capnp.remove_import_hook()
op = fuel_mpg.OPENPILOT
log = capnp.load(op + '/cereal/log.capnp', imports=[op + '/cereal', op, fuel_mpg.OPENDBC_CAR])
evs = []
for t in (1, 2, 3):
  e = log.Event.new_message(logMonoTime=t)
  e.init('can', 1)
  evs.append(e.to_bytes())
raw = b''.join(evs)
end, tail = fuel_mpg.complete_prefix(raw[:-7])
assert tail > 0
assert [e.logMonoTime for e in log.Event.read_multiple_bytes(raw[:-7][:end])] == [1, 2]
assert fuel_mpg.complete_prefix(raw) == (len(raw), 0)
print('OK')
"""
  r = subprocess.run([sys.executable, '-I', '-c', code], capture_output=True, text=True)
  assert r.returncode == 0 and 'OK' in r.stdout, r.stderr[-500:]
