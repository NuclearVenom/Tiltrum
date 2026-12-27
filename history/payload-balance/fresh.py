"""Reproduce both independent Gazebo populations. Each has 100 designs x 7 scenarios.
"""
import csv
import numpy as np
D=np.pi/180
PARAMS="mass height gyration radius wheels torque free_speed lag payload ph pd shift impulse grip delay tilt gbias abias counts seed lash rotor coulomb viscous dead voltage sag rolling kinetic incline edge patch encoder_side scale_error gap_init extra_noise".split()
SCENARIOS=['Empty','Low load','High load','Off-center','Sliding load','Push','Combined stress']

def case(robot,scene,rng,level=1):
    m,h,j,r,mw,tq,free,lag,counts=robot
    u=rng.uniform
    sign=lambda: rng.choice([-1,1])
    load=shift=offset=kick=0.
    if scene not in (0,5): load=m*u(.40,.80)
    pheight=h*(.55 if scene==1 else 1.85 if scene==2 else 1.18)
    if scene in (3,4,6):
        offset=sign()*h*u(.14,.30)
        shift=int(scene in (4,6))
    if scene in (5,6): kick=sign()*(m+mw+load)*u(.14,.42)
    grip=u(.55,.95); delay=rng.integers(0,3)
    if scene==6:
        grip=u(.32,.55); tq*=.68; free*=.83; lag*=1.25; delay=rng.integers(2,5)
    return [m*u(.93,1.07),h*u(.90,1.10),j*u(.9,1.1),r,mw,tq*u(.88,1.12),
            free,lag*u(.82,1.18),load,pheight,offset,shift,kick,grip,delay,
            sign()*D*u(1,7)*level, D*u(-.16,.16), D*u(-.23,.23),counts,
            rng.integers(1,2**32-1)]


def designs(seed,n):
    rng=np.random.default_rng(seed); u=rng.uniform
    for rep in range(n):
        name='New'
        h=np.exp(u(np.log(.07),np.log(.62)))
        m=np.exp(u(np.log(.40),np.log(14)))
        r=u(.032,.115)
        robot=(m,h,h*u(.35,1.15),r,m*u(.13,.32),m*9.81*r*u(.36,1.30),
               u(1.70,3.90),u(.008,.022),rng.choice([600,900,1440,2048]))
        dr=[D*u(.35,2.0),np.exp(u(np.log(.025),np.log(.28))),u(.009,.042),
            u(.025,.15),u(.002,.021),u(.89,1.),u(.02,.12)]
        # Fix reflected inertia per design. Express it as a fraction of mass before adding cargo.
        enc=rng.choice([0.,1.],p=[.25,.75])
        err=u(-.014,.014)
        for sc,scenario in enumerate(SCENARIOS):
            data=case(robot,sc,rng)
            added=dr.copy()
            added[1]*=(robot[0]+robot[4])/(data[0]+data[4]+data[8])
            more=[u(.006,.025),u(.72,.94),D*u(-1.5,1.5),u(.04,.36),u(.62,1),
                  enc,err,u(-1,1),u(.02,.34)]
            yield [name,rep,scenario,*data,*added,*more]


def generate(filename,seed):
    rng=np.random.default_rng(seed+1)
    # Balanced choice of stronger side. One mismatch per design, fixed across scenarios.
    signs=rng.permutation(np.repeat([-1,1],50))
    asym=signs*rng.uniform(.02,.12,100)
    with open(filename,'w') as f:
        out=csv.writer(f,lineterminator='\n')
        out.writerow(['id','robot','design','scenario']+PARAMS+['asym'])
        for i,row in enumerate(designs(seed,100)):
            out.writerow([i,*row,asym[row[1]]])

if __name__=='__main__':
    generate('fresh.csv',39087123)
    generate('confirm.csv',83907281)
