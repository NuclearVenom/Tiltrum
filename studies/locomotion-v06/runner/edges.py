"""Make a distinct mapped-sill experiment plus paired location sensitivity tests.
All firmware receives is an optional, approximate, signed encoder waypoint.
The metric and input command generator remain unchanged.
"""
from pathlib import Path
import shutil,csv,random,sys
for g,seed in [('test',941236),('gztest',771194)]:
    dest=Path('build/edges');dest.mkdir(parents=True,exist_ok=True)
    with open(f'inputs/{g}_motion.csv') as f:
        rows=[r for r in csv.DictReader(f) if int(r['id'])%12==11]
    with open(dest/(g+'_motion.csv'),'w') as out,open('results/'+g+'_edges.csv','w') as meta:
        w=csv.DictWriter(out,list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
        k=csv.writer(meta);k.writerow(['id','front_m','varied_front_m','map_error_m'])
        rnd=random.Random(seed)
        for r in rows:k.writerow([r['id'],.52,rnd.uniform(.46,.635),rnd.uniform(-.04,.04)])
s=Path('mobile.cpp').read_text().replace('Physics robot(p);robot.terrain=j;', '''Physics robot(p);robot.terrain=j;
    auto hw=hint.at(id);
    robot.edgeX=shifted?hw.first:.52;
    if(cued&&!controller.planSill(float(robot.edgeX+hw.second),true))throw runtime_error("hint");''')
s=s.replace('using namespace std;','''#include <map>
using namespace std;
map<int,pair<double,double>> hint;
bool shifted=false,cued=false;''')
s=s.replace('string g=argv[1];', '''string g=argv[1];ifstream hints(g+"_edges.csv");
    string line;getline(hints,line);while(getline(hints,line)){
        replace(line.begin(),line.end(),',',' ');istringstream in(line);
        int id;double base,x,e;in>>id>>base>>x>>e;hint[id]={x,e};
    }
    string mode=getenv("EDGE_MODE");shifted=(mode!="mapped");cued=(mode!="varied");''')
s=s.replace('g+"_motion.csv");\n    out', 'g+"_"+mode+".csv");\n    out')
s=s.replace('id%60==2||id%60==7||id%60==11||id%60==30||id%60==51||id%60==56','id%60==11')
(dest/'mobile.cpp').write_text(s)
shutil.copytree('fast',dest/'fast',dirs_exist_ok=True)
src=Path('fast/Physics.h').read_text().replace('int terrain=0;', 'int terrain=0;double edgeX=.52;').replace('clamp(at,.52,.67)','clamp(at,edgeX,edgeX+.15)')
(dest/'fast/Physics.h').write_text(src)
x=Path('worlds.py').read_text()
assert '0.595 0 ' in x
x=x.replace('0.595 0 ','{p.front+.075} 0 ').replace('types.SimpleNamespace(task=', 'types.SimpleNamespace(front=fronts[int(row["id"])],task=')
x+='''\nimport os
with open("gztest_edges.csv") as f:
    fronts={int(r["id"]):float(r["front_m" if os.environ["EDGE_MODE"]=="mapped" else "varied_front_m"]) for r in csv.DictReader(f)}
'''
(dest/'worlds.py').write_text(x)
s=Path('gazebo/controller.cpp').read_text()
a=s.index('struct Lane')
s=s[:a]+'''#include <map>
#include <algorithm>
namespace {
struct Planned {
    bool cue=false;
    std::map<int,float> estimates;
    Planned(){
        std::string mode=std::getenv("EDGE_MODE");cue=mode!="varied";
        std::ifstream f("gztest_edges.csv");
        std::string line;std::getline(f,line);
        while(std::getline(f,line)){
            std::replace(line.begin(),line.end(),',',' ');std::istringstream in(line);
            int id;double x,y,e;in>>id>>x>>y>>e;
            estimates[id]=float((mode=="mapped"?x:y)+e);
        }
    }
};
}
'''+s[a:]
s=s.replace('float sensors[]={', '''static Planned plan;
            if(count==0&&plan.cue&&!motion.planSill(plan.estimates.at(id),true))throw std::runtime_error("hint");
            float sensors[]={''')
(dest/'controller.cpp').write_text(s)
