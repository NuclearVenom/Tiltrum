#include "../Tiltrum/src/Tiltrum.h"
#include <cassert>
#include <cmath>
#include <cstdio>
using D=tw::MotionDrive;
static void dead(D::Output o){assert(o.left==0 && o.right==0);}
static D::Output tick(D& d,float a=0){return d.tick(a,0,0,0,0,0,true);}
int main(){
 D d;
 assert(d.status()==D::Off&&!d.request(.1f,0));dead(tick(d));
 assert(!d.begin({NAN})&&!d.begin({0})&&!d.begin({1.4f}));
 assert(d.status()==D::Fault);dead(tick(d));
 assert(d.begin({.25f}));
 tick(d);assert(d.status()==D::Expired);
 assert(d.request(.25f,.8f));
 for(int i=0;i<30;i++){tick(d);assert(d.status()!=D::Expired);}
 float old=d.referenceVelocity();assert(old>0);
 tick(d);assert(d.status()==D::Expired&&d.referenceVelocity()<old);
 for(int i=0;i<40;i++)tick(d);
 assert(!d.referenceVelocity()&&!d.referenceTurn()&&d.healthy());
 assert(!d.request(.66f,0)&&!d.request(0,2.01f)&&!d.request(NAN,.2f));
 tick(d);assert(d.status()==D::Braking);
 d.disarm();dead(tick(d));assert(d.status()==D::Off);
 for(int j=0;j<14;j++){
    float s[6]={};float maxval[]={.52f,9,2.5f,200,8,400};
    if(j<12)s[j/2]=(j%2)?NAN:maxval[j/2];
    assert(d.begin({.25f}));assert(d.request(.1f,0));
    if(j==13)d.abort();
    dead(d.tick(s[0],s[1],s[2],s[3],s[4],s[5],j!=12));
    assert(d.status()==D::Fault&&!d.request(0,0));dead(tick(d));
 }
 assert(d.begin({.2f}));assert(d.request(.65f,2.f));tick(d);assert(d.status()==D::Restricted);
 assert(d.request(.3f,0));tick(d,.24f);assert(d.status()==D::Restricted);
 for(int i=0;i<3000;i++){
    float y=i*.006f;
    assert(d.request(.2f,1.2f));
    auto out=d.tick(.005f*sinf(y),.006f*cosf(y),.2f,i*.001f,1.2f,y,true);
    assert(fabsf(out.left)<=1&&fabsf(out.right)<=1&&d.healthy());
    assert(d.steeringGain()>=.5f&&d.steeringGain()<1.6f);
 }
 d.brake();for(int i=0;i<130;i++)tick(d);
 assert(!d.referenceVelocity()&&!d.referenceTurn()&&d.status()==D::Braking);
 puts("PASS  profile, disarm, freshness, braking, invalid input, combined limits, hold, unwrapped yaw and output bounds");
}
