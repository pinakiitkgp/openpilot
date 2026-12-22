"""usage: python analyze_blendskip.py OUTDIR ROUTE(A|B)   (needs numpy)
Reads OUTDIR/{R}_rd_{off_off,on_on,on_skip}.pkl + {R}_pl_*.csv. Replay only. Configs: T-off, A-on, A-skip (A-on + XCP_BLEND_SKIP_NEARER).
Existing metrics follow analyze.py's definitions; oscillation metrics are on the planner a_target (frames with vEgo>5, consecutive modelV2 frames, 20 Hz)."""
import pickle, sys, csv
import numpy as np
out, R = sys.argv[1], sys.argv[2]
CFG = [('T-off', 'off_off'), ('A-on', 'on_on'), ('A-skip', 'on_skip')]
DT = 0.05
rows = {n: pickle.load(open(f'{out}/{R}_rd_{c}.pkl', 'rb')) for n, c in CFG}
for n, _ in CFG:
  assert [r['t'] for r in rows[n]] == [r['t'] for r in rows['A-on']]
  for r, q in zip(rows[n], rows['A-on']): r['xin'] = q['xin']
drive = lambda rs: [r for r in rs if r['vEgo'] > 5]
mins = len(drive(rows['T-off'])) * DT / 60
def runs(mask, minlen):
  n = k = 0
  for m in list(mask) + [False]:
    if m: k += 1
    else:
      if k >= minlen: n += 1
      k = 0
  return n
def flips(rs): return sum(1 for p, c in zip(rs, rs[1:]) if p['r1']['present'] and c['r1']['present'] and p['r1']['radar'] != c['r1']['radar'] and c['t'] - p['t'] < 0.2e9)
def steps(rs):
  m = [bool(rs[i-2]['r1']['present'] and rs[i]['r1']['present'] and rs[i]['t'] - rs[i-2]['t'] < 0.15e9 and abs(rs[i]['r1']['dRel'] - rs[i-2]['r1']['dRel']) > 3.0) for i in range(2, len(rs))]
  return sum(1 for i, x in enumerate(m) if x and (i == 0 or not m[i-1]))
def near(rs):
  d = [r for r in rs if r['xin'] is not None]; ok = [r for r in d if r['r1']['present'] and abs(r['r1']['dRel'] - r['xin'][0]) <= 3.0]
  return 100 * len(ok) / max(1, len(d))
def pins(rs): return runs([r['r1']['present'] and r['r1']['aLeadK'] <= -2.9 for r in rs], 6)
pl = {}
for n, c in CFG:
  A = {}
  for r in csv.DictReader(open(f'{out}/{R}_pl_{c}.csv')): A[int(r['mm'])] = (float(r['a_target']), float(r['vEgo']))
  pl[n] = A
ts = [r['t'] for r in rows['T-off']]
def aseq(n):
  A = pl[n]; return np.array([A[t][0] for t in ts if t in A and A[t][1] > 5])
def reversals(a, thr=0.3):
  """count sign changes of d(a_target) (direction reversals) where the swing between the extremum and the previous opposite extremum exceeds thr"""
  d = np.diff(a); d = d[d != 0]
  if len(d) == 0: return 0
  # turning points
  pts = [a[0]]; dirn = 0
  da = np.diff(a)
  for i, x in enumerate(da):
    if x == 0: continue
    s = 1 if x > 0 else -1
    if dirn != 0 and s != dirn: pts.append(a[i])
    dirn = s
  pts.append(a[-1])
  n = 0; last = pts[0]
  for p in pts[1:]:
    if abs(p - last) > thr: n += 1; last = p
  return max(0, n - 1)
def episodes(a, thr):
  m = a < thr; n = k = 0; tot = 0
  for x in list(m) + [False]:
    if x: k += 1
    else:
      if k: n += 1; tot += k
      k = 0
  return n, tot * DT
res = {}
for n, _ in CFG:
  rs = drive(rows[n]); a = aseq(n); jerk = np.diff(a) / DT
  e2, d2 = episodes(a, -2.0); e3, d3 = episodes(a, -3.0)
  res[n] = {'flips/min': flips(rs) / mins, 'dRel steps/min': steps(rs) / mins, 'within 3 m of XCP %': near(rs), 'pin runs (aLeadK<=-2.9, >=0.3 s)': pins(rs),
            'min a_target': a.min(), 'a_target reversals/min (|swing|>0.3)': reversals(a) / mins, 'RMS jerk (m/s^3)': float(np.sqrt(np.mean(jerk ** 2))),
            'episodes a<-2 (n)': e2, 'a<-2 total s': d2, 'episodes a<-3 (n)': e3, 'a<-3 total s': d3, 'p99 |jerk|': float(np.percentile(np.abs(jerk), 99))}
print(f'### Route {R} (replay; vEgo>5; driving minutes={mins:.1f})')
print('| metric | ' + ' | '.join(n for n, _ in CFG) + ' |'); print('|---|---|---|---|')
for k in res['T-off']: print(f'| {k} | ' + ' | '.join(f'{res[n][k]:.2f}' for n, _ in CFG) + ' |')
# nearer-handoff events: published source change in A-skip where the jump was > margin nearer
ra, rk = rows['A-on'], rows['A-skip']
ev = []
for i in range(1, len(rk)):
  p, c = rk[i-1]['r1'], rk[i]['r1']
  if p['present'] and c['present'] and rk[i]['t'] - rk[i-1]['t'] < 0.2e9 and rk[i]['xsrc'][0] != rk[i-1]['xsrc'][0] and rk[i-1]['xsrc'][0] != 'none' and c['dRel'] < p['dRel'] - 0.5 and rk[i]['vEgo'] > 5:
    ev.append(i)
print(f'\nnearer handoff events in A-skip (src change, published dRel jumps > 0.5 m nearer in one frame): {len(ev)}')
gains = []; falsen = []
for i in ev:
  tgt = rk[i]['r1']['dRel']
  # first frame within 0.5 m of the new-source dRel, in A-on from the same frame; the live source keeps moving so use A-on target = A-skip's value at each frame
  j = i
  while j < min(len(ra), i + 12) and abs(ra[j]['r1']['dRel'] - rk[j]['r1']['dRel']) > 0.5: j += 1
  # time A-on lags A-skip: frames until A-on is within 0.5 m of A-skip's published value
  gains.append((j - i) * DT if j < min(len(ra), i + 12) else 0.6)
  # false-near: within 1 s (20 frames) the A-skip source flips back or the lead disappears, or dRel goes back to >= old - 0.5 m
  old = rk[i-1]['r1']['dRel']; fn = False
  for j2 in range(i + 1, min(len(rk), i + 21)):
    q = rk[j2]['r1']
    if not q['present'] or rk[j2]['xsrc'][0] == rk[i-1]['xsrc'][0]: fn = True; break
  falsen.append(fn)
if ev:
  g = np.array(gains)
  print(f'A-on lag to reach A-skip dRel (within 0.5 m): mean {g.mean():.2f} s, median {np.median(g):.2f} s, max {g.max():.2f} s (capped 0.6 s = never within 12 frames); jump sizes median {np.median([rk[i-1]["r1"]["dRel"]-rk[i]["r1"]["dRel"] for i in ev]):.2f} m')
  print(f'false-near (source reverted to the old one or lead absent within 1 s): {sum(falsen)}/{len(ev)}')
