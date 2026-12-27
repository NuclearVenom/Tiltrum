"""Generate independent Gazebo lanes directly from the original physical parameters."""
import csv, math, pathlib, types
from math import sin,cos
def inertia(m,jx,jy,jz,z=0,x=0,cross=0):
    return f"""<inertial><pose>{x} 0 {z} 0 0 0</pose><mass>{m}</mass><inertia>
<ixx>{jx}</ixx><iyy>{jy}</iyy><izz>{jz}</izz><ixz>{cross}</ixz></inertia></inertial>"""
def contact(name,shape,mu,pose='0 0 0 0 0 0'):
    return f"""<collision name="{name}"><pose>{pose}</pose><geometry>{shape}</geometry>
<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>"""
def joint(name,parent,child,lo=-1e8,hi=1e8,slide=False):
    kind='prismatic' if slide else 'revolute'
    axis='1 0 0' if slide else '0 1 0'
    return f"""<joint name="{name}" type="{kind}"><parent>{parent}</parent><child>{child}</child>
<axis><xyz>{axis}</xyz><limit><lower>{lo}</lower><upper>{hi}</upper></limit></axis></joint>"""
def lane(p,j,asym=False):
    r=p.radius
    y=10*j
    a=p.incline
    # A finite strip on each side of the friction boundary, in slope coordinates.
    floor=f"""<model name="track{j}"><static>true</static><pose>0 {y} 0 0 {-a} 0</pose><link name="floor">"""
    for k,scale in enumerate([1,p.patch]):
        floor+=contact('strip'+str(k),'<box><size>8 8 .10</size></box>',p.grip*scale*(1+p.kinetic)*.5,
                       f'{p.edge+4*(2*k-1)} 0 -0.05 0 0 0')
    if p.task==10:
        # Exposed cap of a cylinder lying along Y, top at 6% of wheel radius.
        floor+=contact('rounded','<cylinder><radius>0.23</radius><length>6</length></cylinder>',p.grip,
                       f'0.58 0 {0.06*r-.23} 1.5707963267948966 0 0')
    if p.task==11:
        floor+=contact('sill',f'<box><size>0.15 6 {0.09*r}</size></box>',p.grip,
                       f'0.595 0 {0.045*r} 0 0 0')
    floor+='</link></model>' 
    b=f"""<model name="robot{j}"><pose>{-r*sin(a)} {y} {r*cos(a)} 0 {p.tilt} 0</pose>"""
    # Body origin is the midpoint of the axle. Fixed loads use a composite inertia.
    m=p.mass; h=p.height; d=p.pd; pl=0 if p.shift else p.payload
    z=(m*h+pl*p.ph)/(m+pl); x=pl*d/(m+pl)
    reduced=m*pl/(m+pl)
    half=max(.085,1.55*r)
    spread=m*p.gyration**2
    ix=spread+reduced*(p.ph-h)**2
    iy=ix+reduced*d*d
    iz=m*(.50*half)**2+reduced*d*d
    # A lateral mass spread keeps each inertia physically realizable.
    inert=inertia(m+pl,ix+m*(.5*half)**2,iy,iz,z,x,-reduced*d*(p.ph-h))
    b+=f'<link name="body">{inert}</link>'
    if p.shift:
        t=p.payload*(.02*h)**2
        b+=f'<link name="cargo"><pose>0 0 {p.ph} 0 0 0</pose>{inertia(p.payload,t,t,t)}</link>'
        b+=joint('rail','body','cargo',-.36*h,.36*h,True)
    for k in range(2):
        pose=f'<pose>0 {half*(1-2*k)} 0 0 0 0</pose>'
        # Output-referred rotor inertia. Split a small mass from the wheel at its center.
        J=p.rotor*(p.mass+p.payload+p.wheels)*r*r/2
        inert=inertia(.01*p.wheels,.52*J,J,.52*J)
        b+=f'<link name="rotor{k}">{pose}{inert}</link>'
        b+=joint('drive'+str(k),'body','rotor'+str(k))
        w=p.wheels*.5
        inert=inertia(.98*w,.34*w*r*r,.60*w*r*r,.34*w*r*r)
        tire=contact('rubber',f'<sphere><radius>{r}</radius></sphere>',1.25)
        b+=f'<link name="tire{k}">{pose}{inert}{tire}</link>'
        # The lash joint measures wheel angle minus rotor angle.
        halfgap=p.lash*.5
        b+=joint('gap'+str(k),'rotor'+str(k),'tire'+str(k),(p.gap_init-1)*halfgap,(p.gap_init+1)*halfgap)
    return floor+b+'</model>'
def world(robots,sub):
    return f"""<sdf version="1.10"><world name="bench">
<physics name="step" type="ignored"><max_step_size>{.005/sub}</max_step_size><real_time_factor>0</real_time_factor></physics>
<gravity>0 0 -9.81</gravity>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
""" + '\n'.join(lane(p,j) for j,p in enumerate(robots))+'\n</world></sdf>\n'
def source(filename='cases.csv'):
    with open(filename) as f:
        rows=list(csv.DictReader(f))
    keys=[k for k in list(rows[0])[4:] if k!='asym']
    return keys,rows
def write_batch(path,rows,keys,sub):
    robots=[types.SimpleNamespace(task=int(row["id"])%12 if mode==20 else -1,**{k:float(row[k]) for k in keys}) for row,mode,_ in rows]
    path.with_suffix('.sdf').write_text(world(robots,sub))
    path.with_suffix('.dat').write_text(''.join(' '.join(map(str,[row['id'],mode,imb]+[row[k] for k in keys]))+'\n' for row,mode,imb in rows))
