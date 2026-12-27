#include "Physics.h"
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
template<int code> std::string trial(const Input& input,const std::string& path,int drop,int sub=5){
    using C=typename std::conditional<code==4,tw::Calibration,
        tw::Controller<code==1?tw::Fixed:code==2?tw::Hybrid:tw::Adaptive>>::type;
    C c;
    tw::Profile start={};
    if constexpr(code>=1 && code<=3){
        start=host::read(path);
        if(!c.begin(start))throw std::runtime_error("bad import");
        auto check=c.profile();
        if(memcmp(&start,&check,sizeof start))throw std::runtime_error("load mismatch");
    }
    const auto p=input.p;
    Physics robot(p,sub);
    double buffer[16][2]={};
    int nd=int(p[delay]),done=0,missed=0;
    double peak=0,maxTravel=0,maxYaw=0,sqTh=0,sqV=0,sqX=0;
    float s[6]={};
    bool stopped=false;
    for(int i=0;i<2000;++i){
        robot.read(i,s);
        auto m=c.update(s[0],s[1],s[2],s[3],s[4],s[5]);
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
        if(i>=1800){sqTh+=e*e;sqV+=robot.v*robot.v;sqX+=pos;}
        if(peak>35*deg||maxTravel>3){stopped=true;break;}
    }
    if constexpr(code==4){
        if(!stopped)host::save(path,c);
    }else if constexpr(code==1 || code==2){
        auto last=c.profile();
        if(last.length!=start.length || last.mismatch!=start.mismatch ||
           last.yawGain!=start.yawGain || (code==1 && last.response!=start.response))
            throw std::runtime_error("frozen parameter changed");
    }
    double tx=stopped?NAN:sqrt(sqX/200),tv=stopped?NAN:sqrt(sqV/200),te=stopped?NAN:sqrt(sqTh/200)/deg;
    bool success=!stopped && maxTravel<=.75 && tx<=.10 && tv<=.06 && te<=2;
    std::ostringstream r;
    r<<std::setprecision(12)<<input.id<<","<<code<<","<<success<<","<<!stopped<<","<<done*dt
      <<","<<maxTravel<<","<<peak/deg<<","<<tx<<","<<tv<<","<<te<<","<<maxYaw/deg<<","<<missed<<"\n";
    return r.str();
}
int main(int argc,char** argv){
    if(argc<3)throw std::runtime_error("fast-run cal|deploy group [miss period] [limit designs] [physics substeps]");
    bool cal=std::string(argv[1])=="cal";
    std::string run=argv[2],what=cal?"cal":"deploy";
    int drop=argc>3?atoi(argv[3]):0,limit=argc>4?atoi(argv[4]):0,sub=argc>5?atoi(argv[5]):5;
    if(sub<=0||drop<0||(cal && drop))throw std::runtime_error("invalid settings");
    std::string dir="profiles/"+(run=="restart" ? "fast" : run);
    if(cal && fs::exists(dir) && !fs::is_empty(dir))throw std::runtime_error("use an empty calibration directory");
    if(!cal && !fs::exists(dir+"/complete"))throw std::runtime_error("calibration missing");
    fs::create_directories(dir);
    auto jobs=load("inputs/"+run+"_"+what+".csv");
    if(limit>0)jobs.resize(std::min(jobs.size(),size_t(limit*(cal?1:7))));
    std::string file="results/"+run+"_"+what+(drop?"_late":"")+(sub==5?"":"_fine")+".csv";
    std::ofstream out(file);
    out<<"id,active,success,completed,seconds,max_x,peak_deg,tail_x,tail_v,tail_deg,yaw_deg,missed\n";
    std::vector<std::string> results(jobs.size());
    double t0=omp_get_wtime();
    #pragma omp parallel for schedule(dynamic,4)
    for(int j=0;j<int(jobs.size());++j){
        const auto& a=jobs[j];
        std::string prefix=dir+"/"+std::to_string(a.id/7);
        if(cal)results[j]=trial<4>(a,prefix,0,sub);
        else {
            results[j]=trial<0>(a,prefix,drop,sub);
            if(fs::exists(prefix+".bin")){
                results[j]+=trial<1>(a,prefix,drop,sub);
                results[j]+=trial<2>(a,prefix,drop,sub);
                results[j]+=trial<3>(a,prefix,drop,sub);
            }
        }
        if(j%512==0)std::cerr<<j<<"/"<<jobs.size()<<" in "<<omp_get_wtime()-t0<<"s\n";
    }
    for(auto& s:results)out<<s;
    out.close();
    if(cal)std::ofstream(dir+"/complete")<<jobs.size()<<"\n";
    std::cerr<<file<<" completed in "<<omp_get_wtime()-t0<<"s\n";
}
