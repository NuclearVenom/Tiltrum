#include "Physics.h"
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

template<int code> std::string trial(const Input& input,const std::string& path,const std::string& release,int drop,int sub=5){
    constexpr bool fit=code==4||code==5||code==7;
    using Regular=typename std::conditional<fit,tw::Calibration,
        tw::Controller<code==1?tw::Fixed:code==2?tw::Hybrid:tw::Adaptive>>::type;
    using C=typename std::conditional<code==6,tw::Lite,Regular>::type;
    C c;
    tw::Release check;
    if constexpr(fit){
        c.probing=code==4;
        c.settling=code!=5;
    }
    else if constexpr(code!=0){
        auto start=host::read(path);
        if(!c.begin(start))throw std::runtime_error("bad import");
        if constexpr(code!=6)c.balance.suppressChatter(code!=8);
    }
    int total=release.empty()?2000:1200;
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
        if constexpr(!fit)if(!release.empty()){
            bool alarm=false;
            if constexpr(code==6)alarm=c.warning();
            else alarm=c.balance.warning();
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
    if(!release.empty() && !stopped)host::record(release,check);
    double tx=stopped?NAN:sqrt(sqX/200),tv=stopped?NAN:sqrt(sqV/200),te=stopped?NAN:sqrt(sqTh/200)/deg;
    bool success=!stopped && maxTravel<=.75 && tx<=.10 && tv<=.06 && te<=2;
    std::ostringstream r;
    r<<std::setprecision(12)<<input.id<<","<<code<<","<<success<<","<<!stopped<<","<<done*dt
      <<","<<maxTravel<<","<<peak/deg<<","<<tx<<","<<tv<<","<<te<<","<<maxYaw/deg<<","<<missed<<"\n";
    return r.str();
}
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
        auto suffix="/"+std::to_string(a.id/7);
        auto path=data+suffix;
        if(mode!=0 && mode!=7 && mode!=4 && mode!=5 && !fs::exists(path+".bin"))continue;
        auto release=dir=="-"?"":dir+suffix;
        switch(mode){
          case 0: results[j]=trial<0>(a,path,release,drop,sub); break;
          case 1: results[j]=trial<1>(a,path,release,drop,sub); break;
          case 2: results[j]=trial<2>(a,path,release,drop,sub); break;
          case 3: results[j]=trial<3>(a,path,release,drop,sub); break;
          case 4: results[j]=trial<4>(a,path,release,drop,sub); break;
          case 5: results[j]=trial<5>(a,path,release,drop,sub); break;

          case 7: results[j]=trial<7>(a,path,release,drop,sub); break;
          case 8: results[j]=trial<8>(a,path,release,drop,sub); break;
          case 6: results[j]=trial<6>(a,path,release,drop,sub); break;
          default:throw std::runtime_error("invalid mode");
        }
    }
    int n=0;
    for(auto &r:results){out<<r;n+=!r.empty();}
    std::cerr<<argv[2]<<" "<<n<<" rows "<<omp_get_wtime()-t0<<" s\n";
}
