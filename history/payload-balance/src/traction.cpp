#include "ros.hpp"
#include "TwoWheelLoad.h"
#include <stdexcept>
struct Controls::Impl {
    std::vector<TwoWheelLoad> controllers;
};
Controls::Controls():p(new Impl){}
Controls::~Controls()=default;
void Controls::reset(){p->controllers.clear();}
void Controls::apply(size_t j,const double *s,std::vector<double>& a){
    if(j>=p->controllers.size())p->controllers.resize(j+1);
    auto& c=p->controllers[j];
    if(int(s[4])!=7)throw std::invalid_argument("traction executable requires policy 7");
    const int flags=3;
    auto& b=c.balance;
    b.setMode(flags);
    auto m=c.update(s[0],s[1],s[2],s[3],s[5],s[6]);
    a.insert(a.end(),{m.common,b.margin(),double(b.warning()),b.intervention(),
        m.left,m.right,c.mismatch(),c.leftGain(),c.rightGain(),double(m.limited),c.heading(),
        (flags&1)?b.payloadTilt():b.integralTrim(),(flags&1)?b.payloadRate():0.f,
        b.weakDrive(),b.assist(),b.integralTrim()});
}
