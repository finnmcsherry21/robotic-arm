import sys; import os; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import fm_gearbox_opt as GO, numpy as np, itertools
P0=84.0
def run(R, rp, e, t, nd, pin_r, Ts, N=26, clr=0.16):
    d = GO.Design(R=R, rp=rp, e=e, ndisc=nd, pin_r=pin_r, clr=clr, pin_clr=0.10, t=t, N=N, name='x')
    out=[]
    for T in Ts:
        Td=T/nd*(1.2 if nd==2 else 1)
        L=[d.lobe_share(Td, th) for th in np.linspace(0, 2*np.pi/N, 4, endpoint=False)]
        out.append(round(P0/max(x["p0max"] for x in L),2))
    return d,out
sz=sys.argv[1]
if sz=='L': Rs=(28,29,30); nd=2; pr=18.2; Ts=(8.45,17.86); ts=(6,7,8)
else: Rs=(26,27,28); nd=1; pr=17.6; Ts=(2.57,5.23); ts=(6,7,8)
res=[]
for R,rp,e,t in itertools.product(Rs,(2.0,2.25,2.5,2.75,3.0),(0.6,0.65,0.7,0.75,0.8),ts):
    if e*26/R>0.8: continue
    try: d,o=run(R,rp,e,t,nd,pr,Ts)
    except Exception as ex: continue
    if d.tip_r<1.0: continue
    lm=d.lost_motion()
    res.append((o[1],o[0],R,rp,e,t,round(d.tip_r,2),round(lm['lobes'],1),round(d.hole_d,2)))
res.sort(reverse=True)
for r in res[:25]: print(r)
print('--- smallest size with stall>=1')
for r in sorted([r for r in res if r[0]>=1.0], key=lambda r:(r[2],r[5])) [:15]: print(r)
