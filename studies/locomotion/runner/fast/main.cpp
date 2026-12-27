#include "Physics.h"
#include "../src/Reference.h"
#include "../src/Lite.h"
#include "../src/Host.h"
#include <vector>
#include <array>
#include <sstream>
#include <iostream>
#include <filesystem>
#include <cstdlib>
#include <stdexcept>
#include <omp.h>
using namespace bench;
namespace fs=std::filesystem;
struct Input {int id; double p[nparam];};
std::vector<Input> load(const std::string& name){
    std::ifstream in(name);
    if(!in)throw std::runtime_error(name);
    std::string line,field;
    getline(in,line);
    std::vector<Input> data;
    while(getline(in,line)){
        std::istringstream s(line);
        Input u={};getline(s,field,',');u.id=std::stoi(field);
        for(int i=0;i<3;i++)getline(s,field,',');
        for(double &x:u.p){if(!getline(s,field,','))throw std::runtime_error("input truncated");x=stod(field);}
        if(getline(s,field,','))throw std::runtime_error("surplus input");
        data.push_back(u);
    }
    return data;
}
// Each instantiation starts with a fresh controller, drivetrain, sensor
// integrators, origins and command history. No ground truth enters the fit.

template<int code> std::string trial(const Input& input,const std::string& path,const std::string& release,int drop,int sub=5,const tw::Gains* gains=nullptr){
    constexpr bool fit=code==4||code==9||code==8;
    using F=std::conditional_t<code==4,tw::Calibration,std::conditional_t<code==8,tw::LegacyFit,tw::SingleFit>>;
    using C=std::conditional_t<fit,F,std::conditional_t<(code>=11),tw::Reference<code>,tw::Lite>>;
    C c;
    tw::Release check;tw::Evidence ev;
    if constexpr(code==6 || code==10){
        auto p=code==6 ? host::read(path):host::one(path).expand();
        if(!c.begin(p))throw std::runtime_error("bad import");
    }else if constexpr(code>=11){if(gains)c.k=*gains;}
    int total=release.empty()||release.find("/plus/")!=std::string::npos||release.find("/minus/")!=std::string::npos?2000:1200;
    std::ofstream recording;
    if(!release.empty())recording.open(release+"_"+std::to_string(input.id)+".raw",std::ios::binary);
    const auto p=input.p;
    Physics robot(p,sub);
    double buffer[16][2]={};
    int nd=int(p[delay]),done=0,missed=0;
    double peak=0,maxTravel=0,maxYaw=0,sqTh=0,sqV=0,sqX=0;
    float s[6]={};
    bool stopped=false;
    for(int i=0;i<total;++i){
        robot.read(i,s);
        auto m=c.update(s[0],s[1],s[2],s[3],s[4],s[5]);
        if constexpr(fit)host::event(path,c,i,s[0],s[3],m.left,m.right);
        if constexpr(code==6 || code==10)if(!release.empty()){
            const float frame[]={s[0],s[1],s[2],s[3],s[4],s[5],m.left,m.right};
            if(!recording.write((const char*)frame,sizeof frame))throw std::runtime_error("cannot record");
            bool alarm=false;
            alarm=c.warning();
            ev.sample(i,s[0],s[1],s[2],s[3],s[4],m.common,c.driveMargin(),c.driveResponse());
            check.observe(s[0],s[1],s[2],s[3],alarm);
        }
        if(!(fabs(m.left)<=1 && fabs(m.right)<=1 && fabs(.5*(m.left+m.right)-m.common)<1.e-6))
            throw std::runtime_error("motor output");
        bool late=drop && (i%drop==drop-1);
        if(late)++missed;
        // On a missed motor-write slot the driver holds both previous commands.
        buffer[i%16][0]=late?buffer[(i+15)%16][0]:m.left;
        buffer[i%16][1]=late?buffer[(i+15)%16][1]:m.right;
        for(int j=0;j<sub;++j)robot.step(buffer[(i+16-nd)%16],(i*sub+j+.00001)*robot.h);
        done=i+1;
        double e=robot.error(done*dt);
        double pos=robot.x*robot.x+robot.y*robot.y;
        if(!std::isfinite(e+pos+robot.yaw+robot.v))throw std::runtime_error("nonfinite state");
        maxTravel=std::max(maxTravel,sqrt(pos));peak=std::max(peak,fabs(e));
        maxYaw=std::max(maxYaw,fabs(robot.yaw));
        if(i>=total-200){sqTh+=e*e;sqV+=robot.v*robot.v;sqX+=pos;}
        if(peak>35*deg||maxTravel>3){stopped=true;break;}
    }
    if constexpr(fit){if(!stopped)host::save(path,c);}
    if(!release.empty() && !stopped && input.id%32==0){host::record(release,check);host::evidence(release,ev);}
    double tx=stopped?NAN:sqrt(sqX/200),tv=stopped?NAN:sqrt(sqV/200),te=stopped?NAN:sqrt(sqTh/200)/deg;
    bool success=!stopped && maxTravel<=.75 && tx<=.10 && tv<=.06 && te<=2;
    std::ostringstream r;
    r<<std::setprecision(12)<<input.id<<","<<code<<","<<success<<","<<!stopped<<","<<done*dt
      <<","<<maxTravel<<","<<peak/deg<<","<<tx<<","<<tv<<","<<te<<","<<maxYaw/deg<<","<<missed<<"\n";
    return r.str();
}
#ifndef TUNING
int main(int argc,char** argv){
    if(argc!=8)throw std::runtime_error("model input.csv results.csv code profiles direction-dir|- drop substeps");
    int mode=atoi(argv[3]),drop=atoi(argv[6]),sub=atoi(argv[7]);
    std::string data=argv[4],dir=argv[5];
    auto jobs=load(argv[1]);
    std::ofstream out(argv[2]);
    if(!out)throw std::runtime_error("bad output");
    out<<"id,active,success,completed,seconds,max_x,peak_deg,tail_x,tail_v,tail_deg,yaw_deg,missed\n";
    std::vector<std::string> results(jobs.size());
    double t0=omp_get_wtime();
    #pragma omp parallel for schedule(dynamic,4)
    for(int j=0;j<int(jobs.size());++j){
        auto &a=jobs[j];
        auto suffix="/"+std::to_string(a.id/32);
        auto path=data+suffix;
        if((mode==6 || mode==10) && !fs::exists(path+".bin"))continue;
        auto release=dir=="-"?"":dir+suffix;
        switch(mode){
          case 4: results[j]=trial<4>(a,path,release,drop,sub); break;
          case 6: results[j]=trial<6>(a,path,release,drop,sub); break;
          case 8: results[j]=trial<8>(a,path,release,drop,sub); break;
          case 9: results[j]=trial<9>(a,path,release,drop,sub); break;
          case 10: results[j]=trial<10>(a,path,release,drop,sub); break;
          case 11: results[j]=trial<11>(a,path,release,drop,sub); break;
          case 12: results[j]=trial<12>(a,path,release,drop,sub); break;
          case 13: results[j]=trial<13>(a,path,release,drop,sub); break;
          default:throw std::runtime_error("invalid mode");
        }
    }
    int n=0;
    for(auto &r:results){out<<r;n+=!r.empty();}
    std::cerr<<argv[2]<<" "<<n<<" rows "<<omp_get_wtime()-t0<<" s\n";
}

#endif
