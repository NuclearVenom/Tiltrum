#include <initializer_list>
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
// An explicit gesture is required for a map cue. Its use never bypasses a
// missing sensor, expired request, brake or disarm.
struct Extra {
  Extra(){
    D normal,cued;
    assert(!cued.planSill(.5f,true));
    assert(normal.begin({.26f})&&cued.begin({.26f}));
    assert(!cued.planSill(.5f,false)&&!cued.planSill(NAN,true)&&!cued.planSill(-1,true));
    assert(cued.planSill(.5f,true));
    bool active=false;
    float x=0;
    for(int i=0;i<650;i++){
      float v=i<400?i*.000625f:.25f;
      assert(normal.request(v,0)&&cued.request(v,0));
      auto a=normal.tick(0,0,v,x,0,0,true),b=cued.tick(0,0,v,x,0,0,true);
      x+=.005f*v;
      if(x<.18f)assert(a.left==b.left);
      if(a.left!=b.left)active=true;
    }
    assert(active);
    cued.brake();assert(!cued.planSill(.6f,true));
    dead(cued.tick(0,0,0,0,0,0,false));
    assert(cued.status()==D::Fault&&!cued.planSill(.7f,true));
    for(float length:{.052f,.21f,.48f,1.32f}){
      for(float sign:{1.f,-1.f}){
        assert(cued.begin({length}));
        for(int i=0;i<450;i++){
            assert(cued.request(sign*.65f,0));cued.tick(0,0,sign*.65f,sign*i*.00325f,0,0,true);
        }
        cued.brake();
        for(int i=0;i<200;i++){
            float before=cued.referenceVelocity();
            tick(cued);
            assert(sign*cued.referenceVelocity()>=0 && fabsf(cued.referenceVelocity())<=fabsf(before));
        }
        assert(cued.referenceVelocity()==0&&cued.healthy());
      }
    }
    puts("PASS  guarded map cues, sensor priority and bidirectional reference decay");
  }
} extra;
