#include "ros.hpp"
#include "TwoWheelYaw.h"
struct Controls::Impl {
    std::vector<TwoWheelYaw> controllers;
};
Controls::Controls():p(new Impl){}
Controls::~Controls()=default;
void Controls::reset(){p->controllers.clear();}
void Controls::apply(size_t j,const double *s,std::vector<double>& a){
    if(j>=p->controllers.size())p->controllers.resize(j+1);
    auto& c=p->controllers[j];
    if(s[4]==1){
        float u=c.balance.update(s[0],s[1],s[2],s[3]);
        a.insert(a.end(),{u,c.balance.margin(),double(c.balance.warning()),c.balance.intervention(),
                          u,u,0,0,0,0,0});
    }else{
        auto m=c.update(s[0],s[1],s[2],s[3],s[5],s[6],s[4]==2);
        a.insert(a.end(),{m.common,c.balance.margin(),double(c.balance.warning()),c.balance.intervention(),
                          m.left,m.right,c.mismatch(),c.leftGain(),c.rightGain(),double(m.limited),c.heading()});
    }
}
