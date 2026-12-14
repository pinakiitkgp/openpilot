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
