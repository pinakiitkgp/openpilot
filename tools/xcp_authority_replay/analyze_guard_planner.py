"""Planner a_target episode counts from ~/.cache/xcp_authority_tmp/o/g_{R}_pl_{off_off,on_on,on_guard}.csv (planner_replay.py on the matching radard pickles). Replay only."""
import csv,os,sys
O=os.path.expanduser('~/.cache/xcp_authority_tmp/o')
for R in 'AB':
  print(f'### Route {R} planner a_target (replay only, open-loop; all frames)')
  print('| metric | baseline | authority | authority+guard |'); print('|---|---|---|---|')
  res={}
  for n,c in [('baseline','off_off'),('authority','on_on'),('guard','on_guard')]:
    rows=sorted((int(r['mm']),float(r['a_target']),float(r['vEgo'])) for r in csv.DictReader(open(f'{O}/g_{R}_pl_{c}.csv')))
    a=[x[1] for x in rows]
    def eps(thr):
      n_=k=tot=0
      for x in a+[0]:
        if x<thr: k+=1
        else:
          if k: n_+=1; tot+=k
          k=0
      return n_,tot*0.05
    e25=eps(-2.5); e2=eps(-2.0); e35=eps(-3.5)
    res[n]=[len(a),min(a),e25[0],e25[1],e35[0],e35[1],e2[0]]
  for i,l in enumerate(['frames','min a_target','episodes a<-2.5','a<-2.5 total s','episodes a<-3.5','a<-3.5 total s','episodes a<-2.0']):
    print(f'| {l} | '+' | '.join(f'{res[n][i]:.2f}' if isinstance(res[n][i],float) else str(res[n][i]) for n in ['baseline','authority','guard'])+' |')
