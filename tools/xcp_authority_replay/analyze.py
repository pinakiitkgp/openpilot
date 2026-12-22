"""usage: python3 analyze.py OUTDIR ROUTE(A|B) [--no-planner]
Reads OUTDIR/{R}_rd_{off_off,on_off,on_on}.pkl (+ {R}_pl_*.csv) and prints the metric table. Replay only; frames with vEgo > 5 unless noted.
Columns: T-off = assist toggle off (== logged radard, the positive control); A-off = toggle on, XCP_RANGE_AUTHORITY off (current assist);
A-on = toggle on, XCP_RANGE_AUTHORITY on (this change)."""
import pickle, sys, csv, os, statistics as st
import numpy as np
out, R = sys.argv[1], sys.argv[2]; planner = '--no-planner' not in sys.argv
CFG = [('T-off', 'off_off'), ('A-off', 'on_off'), ('A-on', 'on_on')]
RTC = 1.52
DT = 0.05
rows = {n: pickle.load(open(f'{out}/{R}_rd_{c}.pkl', 'rb')) for n, c in CFG}
# the XCP in-lane reference is config independent but only recorded when the snapshot is injected: take it from A-off for every config
for n, _ in CFG:
  assert [r['t'] for r in rows[n]] == [r['t'] for r in rows['A-off']]
  for r, q in zip(rows[n], rows['A-off']): r['xin'] = q['xin']
def runs(mask, minlen):
  n = 0; k = 0
  for m in list(mask) + [False]:
    if m: k += 1
    else:
      if k >= minlen: n += 1
      k = 0
  return n
def drive(rs): return [r for r in rs if r['vEgo'] > 5]
def flips(rs):
  n = 0
  for p, c in zip(rs, rs[1:]):
    a, b = p['r1'], c['r1']
    if a['present'] and b['present'] and a['radar'] != b['radar'] and c['t'] - p['t'] < 0.2e9: n += 1
  return n
def steps(rs):
  m = []
  for i in range(2, len(rs)):
    a, b = rs[i-2]['r1'], rs[i]['r1']
    m.append(bool(a['present'] and b['present'] and rs[i]['t'] - rs[i-2]['t'] < 0.15e9 and abs(b['dRel'] - a['dRel']) > 3.0))
  # distinct events: rising edges
  return sum(1 for i, x in enumerate(m) if x and (i == 0 or not m[i-1]))
def near_xcp(rs):
  d = [r for r in rs if r['xin'] is not None]
  ok = [r for r in d if r['r1']['present'] and abs(r['r1']['dRel'] - r['xin'][0]) <= 3.0]
  return len(ok), len(d)
def pinned(rs):
  return runs([r['r1']['present'] and r['r1']['aLeadK'] <= -2.9 for r in rs], 6)
res = {}
print(f'### Route {R} (replay only; frames with vEgo>5; radard frames={len(rows["T-off"])}, driving minutes={len(drive(rows["T-off"]))*DT/60:.1f})')
hdr = '| metric | ' + ' | '.join(n for n, _ in CFG) + ' |'
print(hdr); print('|' + '---|' * (len(CFG) + 1))
def line(name, f):
  print(f'| {name} | ' + ' | '.join(f(drive(rows[n]), n) for n, _ in CFG) + ' |')
mins = len(drive(rows['T-off'])) * DT / 60
line('lead radar<->vision flips (per min)', lambda rs, n: f'{flips(rs)} ({flips(rs)/mins:.2f}/min)')
line('dRel steps >3 m in 0.1 s (events)', lambda rs, n: f'{steps(rs)} ({steps(rs)/mins:.2f}/min)')
line('XCP in-lane frames with published dRel within 3 m of XCP', lambda rs, n: '{}/{} = {:.1f}%'.format(*near_xcp(rs), 100 * near_xcp(rs)[0] / max(1, near_xcp(rs)[1])))
line('aLeadK <= -2.9 for >= 0.3 s (runs, leadOne)', lambda rs, n: str(pinned(rs)))
# bands: fix - baseline (A-off), and fix - toggle off
def band(a, b, lo, hi):
  d = [x['r1']['dRel'] - y['r1']['dRel'] for x, y in zip(rows[b], rows[a]) if x['vEgo'] > 5 and x['r1']['present'] and y['r1']['present'] and x['r1']['radar'] and y['r1']['radar'] and lo <= y['r1']['dRel'] < hi]
  return d
for lo, hi in ((0, 20), (20, 40), (40, 60), (60, 200)):
  for base in ('A-off', 'T-off'):
    d = band(base, 'A-on', lo, hi)
    if d: print(f'| dRel (A-on minus {base}) both radar, base dRel {lo}-{hi} m | median {np.median(d):+.2f}, p90 {np.percentile(d, 90):+.2f}, p90|.| {np.percentile(np.abs(d), 90):.2f}, n={len(d)} | | |')
# bridge
rs = rows['A-on']; xb = [r['xb'][0] for r in rs]
bf = sum(xb); ep = []; k = None
for i, r in enumerate(rs):
  if r['xb'][0] and k is None: k = i
  if not r['xb'][0] and k is not None: ep.append((k, i - 1, r['xend'][0])); k = None
if k is not None: ep.append((k, len(rs) - 1, None))
why = {}
for e in ep: why[e[2]] = why.get(e[2], 0) + 1
print(f'\nbridge (A-on): frames={bf} ({bf*DT:.1f} s), episodes={len(ep)}, durations median={st.median([(e[1]-e[0]+1)*DT for e in ep]) if ep else 0:.2f}s max={max([(e[1]-e[0]+1)*DT for e in ep]) if ep else 0:.2f}s, end reasons={why}')
# vision disagreement later: within 2 s after the bridged frame, vision (prob>0.35) differs from the XCP-in-lane dRel by > max(6, 15%)
late = 0; tot = 0
for i, r in enumerate(rs):
  if not r['xb'][0] or r['xin'] is None: continue
  tot += 1
  for j in range(i + 1, min(len(rs), i + 41)):
    m, q = rs[j]['model'], rs[j]['xin']
    if m and q and m[3] > 0.35 and abs(m[0] - RTC - q[0]) > max(6.0, 0.15 * q[0]): late += 1; break
print(f'bridged frames with an XCP in-lane lead and vision disagreeing with XCP within the next 2 s: {late}/{tot}')
# what baseline published at the bridged frames
bl = rows['A-off']; kinds = {}
for i, r in enumerate(rs):
  if r['xb'][0]:
    b = bl[i]['r1']; k = 'absent' if not b['present'] else ('radar' if b['radar'] else 'vision'); kinds[k] = kinds.get(k, 0) + 1
print('A-off published at A-on bridged frames:', kinds)
# xcp-lane lead dRel error
for n, _ in CFG:
  e = [r['r1']['dRel'] - r['xin'][0] for r in drive(rows[n]) if r['xin'] is not None and r['r1']['present']]
  print(f'{n}: published dRel minus XCP in-lane dRel: median {np.median(e):+.2f} p10 {np.percentile(e,10):+.2f} p90 {np.percentile(e,90):+.2f} n={len(e)}')
if planner:
  pl = {}
  for n, c in CFG:
    A = {}
    for r in csv.DictReader(open(f'{out}/{R}_pl_{c}.csv')): A[int(r['mm'])] = (float(r['a_target']), int(r['longActive']), float(r['vEgo']))
    pl[n] = A
  print('\nplanner a_target (replay; frames with vEgo>5, consecutive modelV2 frames)')
  print(hdr); print('|' + '---|' * (len(CFG) + 1))
  ts = [r['t'] for r in rows['T-off']]
  def pstats(n):
    A = pl[n]; seq = [A[t][0] for t in ts if t in A and A[t][2] > 5]
    d = np.abs(np.diff(seq)); j = np.abs(np.array(seq[2:]) - np.array(seq[:-2]))
    m = j > 0.5; ev = int(sum(1 for i in range(len(m)) if m[i] and (i == 0 or not m[i-1])))
    return np.percentile(d, 90), np.percentile(d, 99), ev, len(seq), min(seq)
  S = {n: pstats(n) for n, _ in CFG}
  print('| p90 \\|da\\| frame-to-frame (m/s^2) | ' + ' | '.join(f'{S[n][0]:.3f}' for n, _ in CFG) + ' |')
  print('| p99 \\|da\\| frame-to-frame | ' + ' | '.join(f'{S[n][1]:.3f}' for n, _ in CFG) + ' |')
  print('| a_target jumps >0.5 m/s^2 within 0.1 s (events) | ' + ' | '.join(str(S[n][2]) for n, _ in CFG) + ' |')
  print('| min a_target | ' + ' | '.join(f'{S[n][4]:.2f}' for n, _ in CFG) + ' |')
