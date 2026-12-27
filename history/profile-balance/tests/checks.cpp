#include "../src/Host.h"
#include "../RobotProfile.h"
#include "../fast/Physics.h"
#include "previous.h"
#include <cassert>
#include <iostream>
#include <limits>
#include <array>
#include <sstream>
using namespace bench;
template<tw::Mode Mode> void resetTest(){
    tw::Controller<Mode> a,b;
    tw::Profile p=robotProfile;
    assert(a.begin(p));
    for(int i=0;i<600;i++)a.update(.05f,.1f,.3f,.1f,.15f,.05f);
    assert(a.begin(p)&&b.begin(p));
    assert(a.heading()==0 && a.slipIndicator()==0 && a.balance.payloadTilt()==0);
    assert(!a.balance.warning() && a.balance.updates()==0 && a.yawUpdates()==0);
    for(int i=0;i<2000;i++){
        float t=.005f*i,pitch=.05f*sin(10*t),w=.5f*cos(10*t);
        auto m=a.update(pitch,w,-.25f*w,0,.08f,.08f*t);
        auto n=b.update(pitch,w,-.25f*w,0,.08f,.08f*t);
        assert(m.left==n.left && m.right==n.right);
        assert(fabs(m.left)<=1 && fabs(m.right)<=1);
    }
    auto q=a.profile();
    if(Mode!=tw::Adaptive)assert(p.length==q.length && p.mismatch==q.mismatch && p.yawGain==q.yawGain && a.yawUpdates()==0);
    if(Mode==tw::Fixed)assert(!memcmp(&p,&q,sizeof p)&&a.balance.updates()==0);
    if(Mode!=tw::Fixed)assert(a.balance.updates()>0 && q.response!=p.response);
    if(Mode==tw::Adaptive)assert(a.yawUpdates()>0 && q.length!=p.length);
    p.response=std::numeric_limits<float>::quiet_NaN();
    assert(!a.begin(p));p=robotProfile;
    p.mismatch=.8f;assert(!a.begin(p));
}
void feedback(){
    TwoWheelLoad previous;
    tw::Controller<tw::Adaptive> adaptive;
    for(int i=0;i<10000;i++){
        float t=i*.005f,th=.12f*sin(4*t),w=.48f*cos(4*t),z=.12f*cos(7*t);
        auto a=previous.update(th,w,.11f*sin(9*t),.01f,z,.02f*sin(7*t));
        auto b=adaptive.update(th,w,.11f*sin(9*t),.01f,z,.02f*sin(7*t));
        assert(a.left==b.left && a.right==b.right);
    }
    tw::Calibration empty;
    tw::Profile p=robotProfile;
    assert(empty.finish(p)==tw::Calibration::Incomplete && !p.valid());
    for(int i=0;i<2000;i++)empty.update(0,0,0,0,0,0);
    assert(empty.finish(p)==tw::Calibration::NoExcitation && !p.valid());
}
void physical(){
    std::ifstream f("inputs/fast_cal.csv");
    std::string line,v;getline(f,line);getline(f,line);std::istringstream row(line);
    for(int i=0;i<4;i++)getline(row,v,',');
    double p[nparam];
    for(auto& d:p){getline(row,v,',');d=stod(v);}
    p[tilt]=p[incline]=p[gap_init]=p[asym]=0.;p[grip]=.95;
    const double zero[]={0.,0.},positive[]={.22,.22},turn[]={-.22,.22};
    Physics upright(p),a(p),b(p);
    for(int i=0;i<1000;i++)upright.step(zero,.001*i);
    assert(upright.th==0 && upright.x==0 && upright.yaw==0);
    for(int i=0;i<120;i++){a.step(positive,.001*i); b.step(turn,.001*i);}
    assert(a.x>0 && a.th<0 && fabs(a.yaw)<.0001);
    assert(b.yaw>0 && fabs(b.x)<.0001);
    p[tilt]=.04;
    Physics plus(p);
    p[tilt]=-.04;
    Physics minus(p);
    for(int i=0;i<100;i++){
        plus.step(zero,.001*i);minus.step(zero,.001*i);
    }
    assert(plus.th>.04 && fabs(plus.th+minus.th)<1e-8);
    std::cout<<"Positive drive x "<<a.x<<" pitch "<<a.th<<" differential yaw "<<b.yaw<<"\n";
}
int main(){
    auto p=host::read("profiles/gazebo/0");
    assert(!memcmp(&p,&robotProfile,sizeof p));
    puts("PASS generated header exactly matches the serialized profile");
    feedback();
    puts("PASS original controller parity over 10000 inputs, rejected incomplete or unexcited calibration");
    resetTest<tw::Fixed>();resetTest<tw::Hybrid>();resetTest<tw::Adaptive>();
    puts("PASS reset after prior motion, parameter locks and updates, invalid input profiles");
    physical();
    puts("PASS upright equilibrium, falling signs, mirrored motion, drive and yaw direction");
}
