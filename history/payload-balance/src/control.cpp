#include "ros.hpp"
#include "TwoWheelPayload.h"
#include <stdexcept>
struct Controls::Impl {
    std::vector<TwoWheelPayload> controllers;
};
Controls::Controls():p(new Impl){}
Controls::~Controls()=default;
void Controls::reset(){p->controllers.clear();}
void Controls::apply(size_t j,const double *s,std::vector<double>& a){
    if(j>=p->controllers.size())p->controllers.resize(j+1);
    auto& c=p->controllers[j];
    int flags;
    switch(int(s[4])){
        case 2: flags=0;break; // previous adaptive yaw
        case 4: flags=3;break; // observer and recovery
        case 5: flags=1;break; // observer alone
        case 6: flags=2;break; // weak-drive changes alone
        default: throw std::invalid_argument("unknown policy");
    }
    auto& b=c.balance;
    b.setMode(flags);
    auto m=c.update(s[0],s[1],s[2],s[3],s[5],s[6]);
    a.insert(a.end(),{m.common,b.margin(),double(b.warning()),b.intervention(),
        m.left,m.right,c.mismatch(),c.leftGain(),c.rightGain(),double(m.limited),c.heading(),
        (flags&1)?b.payloadTilt():b.integralTrim(),(flags&1)?b.payloadRate():0.f,
        b.weakDrive(),b.assist(),b.integralTrim()});
}
