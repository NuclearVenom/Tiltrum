"""Frozen paired calibration and deployment draws, all SI and radians.
Each chassis retains identical dimensions, bare mass, motor and encoder
constants across all starts. A tick of delay reserves time for firmware.
"""
import csv,math
import numpy as np
from pathlib import Path
from distribution import PARAMS,SCENARIOS
def generate(group,seed,count):
    rng=np.random.default_rng(seed)
    u=rng.uniform
    def sign():return int(rng.choice([-1,1]))
    D=np.pi/180
    signs=rng.permutation(np.repeat([-1,1],count//2))
    outdir=Path('inputs');outdir.mkdir(exist_ok=True)
    rows=[[],[]]
    for i in range(count):
        h=np.exp(u(np.log(.07),np.log(.62)))
        m=np.exp(u(np.log(.4),np.log(14)))
        j=h*u(.35,1.15)
        r=u(.032,.115); mw=m*u(.13,.32)
        tq=m*9.81*r*u(.36,1.30)
        free=u(1.7,3.9);lag=u(.008,.022)
        counts=rng.choice([600,900,1440,2048])
        lash=u(.35,2)*D; rotor=np.exp(u(np.log(.025),np.log(.28)))*(m+mw)
        friction=[u(.009,.042),u(.025,.15),u(.002,.021)]
        sag=u(.02,.12)
        enc=int(rng.random()<.75); scale=u(-.014,.014)
        b=signs[i]*u(.02,.12); extra=u(.02,.34)
        delay=int(rng.integers(1,4))
        for sc in range(-1,7):
            cal=sc<0; stress=sc==6
            load=0 if sc in (-1,0,5) else m*u(.4,.8)
            ph=h*(.55 if sc==1 else 1.85 if sc==2 else 1.18)
            pd=sign()*h*u(.14,.30) if sc in (3,4,6) else 0
            kick=sign()*(m+mw+load)*u(.14,.42) if sc in (5,6) else 0
            voltage=1 if cal else u(.82,.99)
            grip=.82 if cal else u(.32,.55) if stress else u(.48,.95)
            tilt=D*sign()*(u(3,5) if cal else u(1,7))
            row=[7*i+max(0,sc),group,i,'Calibration' if cal else SCENARIOS[sc],
                 m,h,j,r,mw,tq*(.68 if stress else 1.),free*(.83 if stress else 1.),lag*(1.25 if stress else 1.),
                 load,ph,pd,int(sc in (4,6)),kick,grip,delay+(2 if stress else 0),
                 tilt,D*u(-.16,.16),D*u(-.23,.23),counts,rng.integers(1,2**32-1),
                 lash,rotor/(m+mw+load),*friction,voltage,sag,
                 .012 if cal else u(.006,.025),u(.72,.94),0 if cal else D*u(-1.5,1.5),
                 u(.04,.36),1 if cal else u(.62,1),enc,scale,u(-1,1),extra,b]
            assert len(row)==len(PARAMS)+5
            rows[int(not cal)].append(row)
    for tag,data in zip(['cal','deploy'],rows):
        with (outdir/f'{group}_{tag}.csv').open('w') as f:
            w=csv.writer(f,lineterminator='\n')
            w.writerow(['id','robot','design','scenario',*PARAMS,'asym']);w.writerows(data)
if __name__=='__main__':
    generate('gazebo',8150349,48)
    generate('fast',4682535,1024)
