#include "ros.hpp"
#include "../src/Lite.h"
#include "../src/Host.h"
#include <cstdlib>
#include <stdexcept>
struct Lane {
    tw::Calibration cal;
    tw::Lite lite;
    tw::Controller<tw::Fixed> fixed;
    tw::Controller<tw::Hybrid> hybrid;
    tw::Controller<tw::Adaptive> adaptive;
    int count=0;
    tw::Release check;
    const char* validation=std::getenv("VALIDATE");
    template<class C, class M> void send(C& c,M m,std::vector<double>& a){
        auto& b=c.balance;
        a.insert(a.end(),{m.common,b.margin(),double(b.warning()),b.intervention(),
            m.left,m.right,c.mismatch(),c.leftGain(),c.rightGain(),double(m.limited),c.heading(),
            b.payloadTilt(),b.payloadRate(),b.weakDrive(),b.assist(),b.integralTrim()});
    }
    template<class C> void run(C& c,const double* s,std::vector<double>& a,const std::string& path){
        if(count==0 && int(s[4])!=0 && !c.begin(host::read(path)))throw std::runtime_error("load");
        if(count==0 && int(s[4])!=0)c.balance.suppressChatter(true);
        send(c,c.update(s[0],s[1],s[2],s[3],s[5],s[6]),a);
        if(validation && *validation){
            check.observe(s[0],s[1],s[2],s[3],c.balance.warning());
            if(count==1199)host::record(std::string(validation)+"/"+std::to_string(int(s[7])),check);
        }
    }
    void tick(const double*s,std::vector<double>& a){
        if(s[4]<0){a.insert(a.end(),NOUT,0.);return;}
        auto path=std::string(std::getenv("PROFILE_DIR"))+"/"+std::to_string(int(s[7]));
        switch(int(s[4])){
          case 4: case 5: case 7: {
            cal.probing=s[4]==4;cal.settling=s[4]!=5;
            auto m=cal.update(s[0],s[1],s[2],s[3],s[5],s[6]);
            send(cal.robot,m,a);
            if(count==1999) host::save(path,cal);
            break;
          }
          case 6: {
            if(count==0 && !lite.begin(host::read(path)))throw std::runtime_error("lite load");
            auto m=lite.update(s[0],s[1],s[2],s[3],s[5],s[6]);
            // Only common, margin, warning, wheel commands and limited are
            // instrumented for Lite. Zero placeholders are not used for scoring.
            a.insert(a.end(),{m.common,lite.driveMargin(),double(lite.warning()),0.,m.left,m.right,0.,0.,0.,double(m.limited),0.,0.,0.,0.,0.,0.});
            if(validation && *validation){
                check.observe(s[0],s[1],s[2],s[3],lite.warning());
                if(count==1199)host::record(std::string(validation)+"/"+std::to_string(int(s[7])),check);
            }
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
