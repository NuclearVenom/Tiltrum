"""Exploratory paired hardware changes after freezing the controller."""
from compare import *
p=read_csv(RES/'cases.csv')
# A whole extra tick to allow for computing, sensing and submitting the command.
q=p.copy()
q.delay+=1
suite(q,'latency')
# One multiplier per chassis across all loads. No change in controller tuning.
# Torque only. Other motor and chassis properties are held constant.
r=p.torque/(p.radius*9.81*(p.mass+p.payload))
worst=r.groupby(p.design).transform('min')
q=p.copy()
scale=(.5/worst).clip(lower=1)
q.torque*=scale
print('Scales on designs',scale.iloc[::7].describe(),(scale.iloc[::7]>1).sum())
suite(q,'sized')
