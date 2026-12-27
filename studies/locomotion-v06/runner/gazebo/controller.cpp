#include "ros.hpp"
#include "../src/Lite.h"
#include "../src/Host.h"
#include "../src/Reference.h"
#include <cstdlib>
#include <stdexcept>
#include "../Mission.h"
struct Lane {
    tw::MotionDrive motion;
    tw::Calibration cal;
    tw::SingleFit one;
    tw::LegacyFit legacy;
    tw::Lite lite;
    tw::Reference<tw::PID> pid;
    tw::Reference<tw::LQR> lqr;
    tw::Reference<tw::RLS> rls;
    std::ofstream recording; int count=0;
    tw::Release check;tw::Evidence ev;
    const char* validation=std::getenv("VALIDATE");
    template<class C> void step(C& c,const double* s,std::vector<double>& a,const std::string& path){
        auto m=c.update(s[0],s[1],s[2],s[3],s[5],s[6]);
        double alarm=0,reserve=0;
        if constexpr(std::is_same_v<C,tw::Lite>){
            alarm=c.warning();reserve=c.driveMargin();
            if(validation && *validation){
                if(!count)recording.open(std::string(validation)+"/"+std::to_string(int(s[7])/32)+"_"+std::to_string(int(s[7]))+".raw",std::ios::binary);
                const float frame[]={float(s[0]),float(s[1]),float(s[2]),float(s[3]),float(s[5]),float(s[6]),m.left,m.right};
                if(!recording.write((const char*)frame,sizeof frame))throw std::runtime_error("cannot record");
                ev.sample(count,s[0],s[1],s[2],s[3],s[5],m.common,c.driveMargin(),c.driveResponse());
                if(count==1199 && int(s[7])%32==0)host::evidence(std::string(validation)+"/"+std::to_string(int(s[7])/32),ev);
                check.observe(s[0],s[1],s[2],s[3],alarm);
                if(count==1199 && int(s[7])%32==0)host::record(std::string(validation)+"/"+std::to_string(int(s[7])/32),check);
            }
        }else if constexpr(std::is_same_v<C,tw::Calibration>||std::is_base_of_v<tw::LegacyFit,C>){
            host::event(path,c,count,s[0],s[3],m.left,m.right);
            if(count==1999)host::save(path,c);
        }
        // Inactive estimator fields are placeholders and never used for scoring.
        a.insert(a.end(),{m.common,reserve,alarm,0.,m.left,m.right,0.,0.,0.,double(m.limited),0.,0.,0.,0.,0.,0.});
    }
    void tick(const double*s,std::vector<double>& a){
        if(s[4]<0){a.insert(a.end(),NOUT,0.);return;}
        auto path=std::string(std::getenv("PROFILE_DIR"))+"/"+std::to_string(int(s[7])/32);
        switch(int(s[4])){
          case 20:{
            int id=int(s[7]);
            if(count==0&&!motion.begin(host::one(std::string(std::getenv("PROFILE_DIR"))+"/"+std::to_string(id/60))))throw std::runtime_error("bad motion profile");
            float sensors[]={float(s[0]),float(s[1]),float(s[2]),float(s[3]),float(s[5]),float(s[6])};
            auto m=route::update(motion,sensors,id%12,count);
            a.insert(a.end(),{.5*(m.left+m.right),motion.reserve(),double(motion.warning()),double(!motion.healthy()),m.left,m.right,
                motion.steeringGain(),motion.referenceVelocity(),motion.referenceTurn(),double(m.limited),0.,0.,0.,0.,0.,0.});
            break;
          }
          case 4:step(cal,s,a,path);break;
          case 8:step(legacy,s,a,path);break;
          case 9:step(one,s,a,path);break;
          case 6:case 10:
            if(!count && !lite.begin(s[4]==6?host::read(path):host::one(path).expand()))throw std::runtime_error("bad profile");
            step(lite,s,a,path);break;
          case 11:step(pid,s,a,path);break;
          case 12:step(lqr,s,a,path);break;
          case 13:step(rls,s,a,path);break;
          default:throw std::runtime_error("unknown policy");
        }
        ++count;
    }
};
struct Controls::Impl {std::vector<Lane> lanes;};
Controls::Controls():p(new Impl){}
Controls::~Controls()=default;
void Controls::reset(){p->lanes.clear();}
void Controls::apply(size_t j,const double *s,std::vector<double>& a){
    if(j>=p->lanes.size())p->lanes.resize(j+1);
    p->lanes[j].tick(s,a);
}
