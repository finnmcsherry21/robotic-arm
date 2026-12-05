import sys; import os; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import fm_gearbox_opt as GO, numpy as np
for sz,kw,T in (('L',dict(R=28.0,rp=2.25,e=0.80,ndisc=2,pin_r=18.2),4.83*1.2),('S',dict(R=26.0,rp=2.0,e=0.75,ndisc=1,pin_r=17.6),1.33*1.2)):
    d=GO.Design(**kw,clr=0.16,pin_clr=0.10,name=sz)
    for lub in ('grease','dry'):
        r=d.evaluate(T,lub,nth=6)
        print(sz,lub,'T',round(T,2),'lobe p0',round(r['lobe_hertz_max'],1),'SF',round(84/r['lobe_hertz_max'],2),'pin p0',round(r['pin_hertz_max'],1),'SF',round(84/r['pin_hertz_max'],2),'eta',round(r['eta'],3),'windup',round(r['windup_arcmin'],1),'k',round(r['stiffness_Nm_per_arcmin'],2))
