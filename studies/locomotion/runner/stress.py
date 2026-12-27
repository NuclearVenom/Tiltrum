"""Build a separate secondary protocol in build/stress. Never edit the primary files."""
import csv,shutil
from pathlib import Path
dest=Path('build/stress')
for p in ['gazebo','src','fast']:shutil.copytree(p,dest/p,dirs_exist_ok=True)
for p in ['CMakeLists.txt','rate.cpp','qualify.cpp','worlds.py','gzmove.py','mobile.cpp']:shutil.copy(p,dest/p)
def sub(s,a,b):
    assert s.count(a)==1
    return s.replace(a,b)
s=Path('Mission.h').read_text()
s=sub(s,'if(j==2){','''if(j==0){
        c.v=.24*(trapezoid(t,2.,.75)-trapezoid(t-2.75,2.,.75));
    }else if(j==2){''')
s=sub(s,'if(c.brake)m.brake();else if(','if(!c.brake && ')
s=sub(s,'return m.tick(s[0],s[1],s[2],s[3],s[4],s[5],true);','''auto out=m.tick(s[0],s[1],s[2],s[3],s[4],s[5],true);
    if(c.brake&&i>=1029&&m.healthy()&&m.status()!=tw::MotionDrive::Expired)
        throw std::runtime_error("expired command still active");
    return out;''')
s=sub(s,'if(j==2)action=', 'if(j==0)action=far>=.336&&far-lastX>=.336;\n        if(j==2)action=')
(dest/'Mission.h').write_text(s)
(dest/'inputs').mkdir(exist_ok=True);(dest/'results').mkdir(exist_ok=True)
for g in ['test','gztest']:
    with open('inputs/'+g+'_motion.csv') as f:
        lines=list(csv.DictReader(f))
    with (dest/'inputs'/(g+'_motion.csv')).open('w') as f:
        w=csv.DictWriter(f,list(lines[0]),lineterminator='\n');w.writeheader()
        for row in lines:
            j=int(row['id'])%12
            if j not in (0,2,5):continue
            row['scenario']={0:'Reversal',2:'Lost command',5:'Push in bend'}[j]
            if j==5:
                row['impulse']=.18*sum(float(row[k]) for k in ['mass','wheels','payload'])*(-1 if int(row['design'])%2 else 1)
            w.writerow(row)
