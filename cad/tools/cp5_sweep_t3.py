import sys; import os; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cp5_sweep_t2.py')).read().split("sz=sys.argv[1]")[0])
import itertools
for sz,R,nd,pr,Ts in (('L',28,2,18.2,(8.45,17.86)),('S',26,1,17.6,(2.57,5.23))):
  for t in (6,7):
    res=[]
    for rp,e in itertools.product((1.75,2.0,2.25,2.5,2.75,3.0),(0.55,0.6,0.65,0.7,0.75,0.8)):
        try: d,o=run(R,rp,e,t,nd,pr,Ts)
        except Exception: continue
        if d.tip_r<1.0: continue
        ev=d.evaluate(Ts[0],'grease',nth=4); lm=d.lost_motion()
        res.append((o[1],o[0],rp,e,t,round(d.tip_r,2),round(lm['lobes']/2,1),round(lm['pins']/2,1),round(ev['eta'],3),round(d.hole_d,2)))
    res.sort(reverse=True); print(sz,t)
    for r in res[:8]: print('  ',r)
