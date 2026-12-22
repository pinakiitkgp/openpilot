"""usage: cmp_origin.py OUTDIR R: published leadOne/leadTwo of the unmodified origin radar.py vs this branch with XCP_RANGE_AUTHORITY off (toggle off and on) must be identical."""
import pickle, sys
o, R = sys.argv[1:3]
for x in ('off', 'on'):
  a = pickle.load(open(f'{o}/{R}_origin_{x}.pkl', 'rb')); b = pickle.load(open(f'{o}/{R}_rd_{x}_off.pkl', 'rb'))
  bad = sum(1 for p, q in zip(a, b) if p['r1'] != q['r1'] or p['r2'] != q['r2'])
  print(R, 'toggle', x, 'frames', len(a), len(b), 'frames with a different leadOne/leadTwo (all fields):', bad)
