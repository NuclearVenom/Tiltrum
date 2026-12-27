#include "ros.hpp"
#include "../src/Host.h"
#include <cstdlib>
#include <stdexcept>
struct Lane {
    tw::Calibration cal;
    tw::Controller<tw::Fixed> fixed;
    tw::Controller<tw::Hybrid> hybrid;
    tw::Controller<tw::Adaptive> adaptive;
    int count=0;
    template<class C, class M> void send(C& c,M m,std::vector<double>& a){
        auto& b=c.balance;
        a.insert(a.end(),{m.common,b.margin(),double(b.warning()),b.intervention(),
            m.left,m.right,c.mismatch(),c.leftGain(),c.rightGain(),double(m.limited),c.heading(),
            b.payloadTilt(),b.payloadRate(),b.weakDrive(),b.assist(),b.integralTrim()});
    }
    template<class C> void run(C& c,const double* s,std::vector<double>& a,const std::string& path){
        if(count==0 && int(s[4])!=0 && !c.begin(host::read(path)))throw std::runtime_error("load");
        send(c,c.update(s[0],s[1],s[2],s[3],s[5],s[6]),a);
    }
    void tick(const double*s,std::vector<double>& a){
        if(s[4]<0){a.insert(a.end(),NOUT,0.);return;}
        auto path=std::string(std::getenv("PROFILE_DIR"))+"/"+std::to_string(int(s[7]));
        switch(int(s[4])){
          case 4: {
            auto m=cal.update(s[0],s[1],s[2],s[3],s[5],s[6]);
            send(cal.robot,m,a);
            if(count==1999) host::save(path,cal);
            break;
          }
          case 0: case 3: run(adaptive,s,a,path);break;
          case 1: run(fixed,s,a,path);break;
          case 2: run(hybrid,s,a,path);break;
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
