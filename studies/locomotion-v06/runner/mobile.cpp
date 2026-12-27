#define TUNING
#include "fast/main.cpp"
#include "Mission.h"
using namespace std;
struct Frame{float s[6];float v,z,brake,l,r;};
string mobile(const Input& a,string root,int trace){
    auto p=a.p;int id=a.id,j=id%12;
    string file=root+"/"+to_string(id/60);
    if(!fs::exists(file+".bin"))return "";
    tw::MotionDrive controller;auto b=host::one(file);
    if(!controller.begin(b))throw runtime_error("profile");
    route::Score score;
    Physics robot(p);robot.terrain=j;
    double buf[16][2]={};int nd=int(p[delay]);
    ofstream view,raw;
    if(trace==id/60 && id%60<12) view.open("build/trail"+to_string(id)+".csv");
    if(trace==id/60 && (id%60==2||id%60==7||id%60==11||id%60==30||id%60==51||id%60==56)){
        raw.open("build/move"+to_string(id)+".raw",ios::binary);raw.write((char*)&b,4);
    }
    for(int i=0;i<route::duration(j)*200;++i){
        Frame f={};robot.read(i,f.s);
        auto m=route::update(controller,f.s,j,i);
        score.drive(m.left,m.right,m.limited,!controller.healthy(),controller.steeringGain(),controller.reserve());
        if(raw.is_open()){
            auto c=route::demand(j,i);f.v=c.v;f.z=c.z;f.brake=c.brake;f.l=m.left;f.r=m.right;
            raw.write((char*)&f,sizeof f);
        }
        buf[i%16][0]=m.left;buf[i%16][1]=m.right;
        for(int t=0;t<5;t++)robot.step(buf[(i+16-nd)%16],(i*5+t+.00001)*robot.h);
        double grad,h=robot.elevation(robot.x,grad);
        score.sample(j,i+1,robot.x,robot.y,robot.yaw,robot.error((i+1)*dt),0,
            robot.v*cos(robot.yaw),robot.v*sin(robot.yaw),h);
        if(view.is_open()&&i%10==9)score.trace(view,id,robot.x,robot.y);
        if(score.hit||score.fault)break;
    }
    return score.row(id,p[radius]);
}
int main(int argc,char** argv){
    if(argc<2)return 1;
    string g=argv[1];auto jobs=load("inputs/"+g+"_motion.csv");
    int trace=argc>2?atoi(argv[2]):-1;
    int n=jobs.size();if(argc>3)n=min(n,atoi(argv[3])*60);
    vector<string> data(n);
    #pragma omp parallel for schedule(dynamic,3)
    for(int i=0;i<n;i++)data[i]=mobile(jobs[i],"build/cache/profiles/"+g+"/single/approved",trace);
    ofstream out("results/"+g+"_motion.csv");
    out<<route::header<<"\n";
    for(auto &s:data)out<<s;
}
