"""positive control: usage control.py RD.pkl. Share of frames where the replayed leadOne matches the logged radarState leadOne (present, radar flag, dRel<0.5 m)."""
import pickle,sys
R=pickle.load(open(sys.argv[1],'rb'))
n=0;st=0;rad=0;dd=0;allm=0;skipped=0
for r in R:
  if r['log1'] is None: skipped+=1; continue
  n+=1; a=r['r1']; b=r['log1']
  s=a['present']==b['present']; st+=s
  rd_=(a['radar']==b['radar']) if s else False; rad+=rd_
  dm=(abs(a['dRel']-b['dRel'])<0.5) if s and a['present'] else s; dd+=dm
  allm+= (s and rd_ and dm)
print('frames',len(R),'with logged',n,'status',st/n,'radar',rad/n,'dRel<0.5',dd/n,'all3',allm/n)
