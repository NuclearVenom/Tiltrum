"""Core simulation interface and scenario generation for the online identification study."""
from pathlib import Path
import os, ctypes as ct, subprocess, json, argparse, time
os.environ["OPENBLAS_NUM_THREADS"]="1"
import numpy as np
import pandas as pd
import scipy.linalg as la
from scipy.optimize import differential_evolution

ROOT=Path(__file__).resolve().parent
os.chdir(ROOT)
RES=Path("results")
RES.mkdir(exist_ok=True)
SRC=Path("simulator.cpp")
if not Path("sim.so").exists() or max(Path(z).stat().st_mtime for z in ["simulator.cpp","guarded_balance.hpp","identify.hpp","predictive.hpp","recover.hpp","drivetrain.inc"])>Path("sim.so").stat().st_mtime:
    subprocess.run("g++ -std=c++17 -O3 -fPIC -shared -fopenmp simulator.cpp -o sim.so".split(),check=True)
lib=ct.CDLL(str(ROOT/'sim.so'))
ptr=ct.c_void_p
lib.batch.argtypes=[ptr,ct.c_int,ptr,ct.c_int,ct.c_int,ct.c_int,ct.c_int,ptr,ptr]
lib.batch.restype=None
D=np.pi/180
PARAMS="mass height gyration radius wheels torque free_speed lag payload ph pd shift impulse grip delay tilt gbias abias counts seed lash rotor coulomb viscous dead voltage sag rolling kinetic incline edge patch encoder_side scale_error gap_init extra_noise".split()
METRICS="completed success seconds max_x peak_deg tail_deg tail_v tail_x rms_cmd sat_s slip_s loss settling_s variation_s slack_s contacts L B updates L_reference B_reference voltage_s free_travel approach_J min_margin first_alarm last_alarm alarm_s first_early last_early pressure_s alarms prior_warning alarm_lead tilt_lead margin100".split()
TRACE="t x v body_deg error_deg estimate_deg cmd motor_Nm trim_deg scale slip_speed odom gap_deg contact_Nm L B updates encoder_v gyro demand free_load play forecast limit margin needed authority mismatch pressure warning".split()
METHODS=['Tilt PD','Nominal LQR','Fixed feedback','Integral trim','Offset observer','Observer + RLS','Guarded integral']
# Empty chassis m, h, pitch radius of gyration about COM, wheel radius, wheel mass total,
# combined current limited torque, no-load speed, torque lag, encoder counts per wheel rev.
ROBOTS={
    'Mini':      (.45,.080,.047,.032,.110,.155,1.95,.009,720),
    'Low box':   (3.8,.112,.111,.057,.69,2.15,2.30,.013,1024),
    'Mid-size':  (2.2,.230,.132,.065,.54,1.62,2.65,.012,1200),
    'Tall mast': (3.1,.505,.320,.082,.76,2.90,3.10,.015,1600),
    'Carrier':   (13.,.345,.215,.110,2.9,15.5,3.65,.018,2048),
    'Low torque':(4.5,.235,.132,.068,.92,1.28,2.05,.020,1200),
}
SCENARIOS=['Empty','Low load','High load','Off-center','Sliding load','Push','Combined stress']

def simulate(par,kind,k,duration=10,sub=5,trace=False):
    p=np.ascontiguousarray(np.atleast_2d(par),dtype=float)
    k=np.ascontiguousarray(np.atleast_2d(k),dtype=float)
    if k.shape[1]==7: k=np.pad(k,((0,0),(0,7)))
    assert p.shape[1]==len(PARAMS) and k.shape[1]==14 and 0<=kind<=25
    assert np.all((p[:,14]>=0)&(p[:,14]<16)) and duration>=1 and sub>=1
    n=int(round(duration*200))
    res=np.empty((len(k),len(p),len(METRICS)))
    path=np.full((n,len(TRACE)),np.nan) if trace else None
    if trace: assert len(k)==len(p)==1
    lib.batch(p.ctypes.data,len(p),k.ctypes.data,len(k),kind,n,sub,res.ctypes.data,
              path.ctypes.data if trace else None)
    if trace: return pd.DataFrame(path,columns=TRACE).dropna()
    return res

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

