"""usage: an.py OUTDIR PREFIX ROUTE   (replay only; needs numpy-free python). Variants: baseline (authority off), authority, authority+guard."""
import pickle, sys
out, pre, R = sys.argv[1:4]
V = [('baseline', 'off_off'), ('authority', 'on_on'), ('guard', 'on_guard')]
rows = {n: pickle.load(open(f'{out}/{pre}{R}_rd_{c}.pkl', 'rb')) for n, c in V}
ts = [r['t'] for r in rows['baseline']]
for n, _ in V: assert [r['t'] for r in rows[n]] == ts, n
t0 = ts[0]
def steps(rs):  # analyze_blendskip.steps: |dRel(i)-dRel(i-2)|>3 m within 0.15 s, run-start count
  m = [bool(rs[i-2]['r1']['present'] and rs[i]['r1']['present'] and rs[i]['t']-rs[i-2]['t'] < 0.15e9 and abs(rs[i]['r1']['dRel']-rs[i-2]['r1']['dRel']) > 3.0) for i in range(2, len(rs))]
  return sum(1 for i, x in enumerate(m) if x and (i == 0 or not m[i-1]))
def flips(rs): return sum(1 for p, c in zip(rs, rs[1:]) if p['r1']['present'] and c['r1']['present'] and p['r1']['radar'] != c['r1']['radar'] and c['t']-p['t'] < 0.2e9)
def reversals(rs, thr=0.5):  # dRel direction reversals with swing > thr m (oscillation), consecutive present frames
  pts = []; last = None; dirn = 0
  d = [r['r1']['dRel'] if r['r1']['present'] else None for r in rs]
  seq = []
  for x in d:
    if x is None: seq.append(None); continue
    seq.append(x)
  n = 0; ext = None; dirn = 0; prev = None
  for x in seq:
    if x is None: ext = prev = None; dirn = 0; continue
    if prev is None: ext = prev = x; continue
    dx = x - prev
    if dx != 0:
      s = 1 if dx > 0 else -1
      if dirn == 0: dirn = s
      elif s != dirn:
        if abs(prev - ext) > thr: n += 1
        ext = prev; dirn = s
    prev = x
  return n
drive = lambda rs: [r for r in rs if r['vEgo'] > 5]
mins = len(drive(rows['baseline'])) * 0.05 / 60
print(f'### Route {R}: {len(ts)} frames, driving(vEgo>5) {mins:.1f} min (replay only)')
print('| metric | baseline | authority | authority+guard |'); print('|---|---|---|---|')
def tab(name, f): print(f'| {name} | ' + ' | '.join(str(f(rows[n])) for n, _ in V) + ' |')
tab('dRel steps (>3 m in 2 frames), all frames', steps)
tab('dRel steps, vEgo>5', lambda rs: steps(drive(rs)))
tab('lead-source flips (radar<->vision), all', flips)
tab('dRel reversals (>0.5 m swing), all frames', reversals)
tab('frames guard active', lambda rs: sum(1 for r in rs if r.get('xg', [False])[0]))
# guard vs authority: never farther
a, g = rows['authority'], rows['guard']
dif = [(r['t'], q['r1']['dRel'] - r['r1']['dRel']) for r, q in zip(a, g) if r['r1']['present'] and q['r1']['present']]
pres_mismatch = sum(1 for r, q in zip(a, g) if r['r1']['present'] != q['r1']['present'])
nf = sum(1 for _, d in dif if d > 1e-9); nn = sum(1 for _, d in dif if d < -1e-9)
print(f'\nguard minus authority published dRel (both present, {len(dif)} frames): farther in {nf} frames (max +{max([d for _,d in dif]+[0]):.4f} m); nearer in {nn} frames (max -{-min([d for _,d in dif]+[0]):.2f} m); presence mismatches {pres_mismatch}')
# other fields unchanged?
ch = 0
for r, q in zip(a, g):
  for k in ('vRel', 'vLead', 'aLeadK', 'vLeadK', 'yRel', 'present', 'radar', 'tid'):
    if r['r1'][k] != q['r1'][k]: ch += 1; break
print(f'frames where any of vRel/vLead/vLeadK/aLeadK/yRel/present/radar/tid of leadOne differs, guard vs authority: {ch}')
# stop episodes: vEgo<0.3 for >=2 s
eps = []; i = 0; n = len(ts)
while i < n:
  if rows['baseline'][i]['vEgo'] < 0.3:
    j = i
    while j < n and rows['baseline'][j]['vEgo'] < 0.3 and (j == i or ts[j]-ts[j-1] < 0.3e9): j += 1
    if (ts[j-1]-ts[i])/1e9 >= 2.0: eps.append((i, j))
    i = j
  else: i += 1
print(f'\nstop episodes (vEgo<0.3 >=2 s): {len(eps)}')
print('| ep | route_t | dur s | lead present % | variant | median pub dRel | min | max | p10 | p90 | guard frames |'); print('|---|---|---|---|---|---|---|---|---|---|---|')
import statistics as st
def q(xs, p): xs = sorted(xs); return xs[min(len(xs)-1, int(p*len(xs)))]
for k, (i, j) in enumerate(eps, 1):
  pres = sum(1 for r in rows['baseline'][i:j] if r['r1']['present'])/(j-i)
  for n, _ in V:
    d = [r['r1']['dRel'] for r in rows[n][i:j] if r['r1']['present']]
    gf = sum(1 for r in rows[n][i:j] if r.get('xg', [False])[0])
    if d: print(f'| {k} | {(ts[i]-t0)/1e9:.1f} | {(ts[j-1]-ts[i])/1e9:.1f} | {100*pres:.0f} | {n} | {st.median(d):.2f} | {min(d):.2f} | {max(d):.2f} | {q(d,.1):.2f} | {q(d,.9):.2f} | {gf} |')
    else: print(f'| {k} | {(ts[i]-t0)/1e9:.1f} | {(ts[j-1]-ts[i])/1e9:.1f} | {100*pres:.0f} | {n} | no lead | | | | | {gf} |')
