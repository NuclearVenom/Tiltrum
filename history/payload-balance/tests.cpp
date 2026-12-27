#include "src/TwoWheelPayload.h"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <algorithm>

static void allocator(){
    float worst=0;
    for(int i=-1000;i<=1000;++i){
        float u=i*.001f;
        for(int j=-250;j<=250;++j){
            float d=j*.008f;
            auto m=TwoWheelPayload::allocate(u,d);
            assert(fabsf(m.left)<=1 && fabsf(m.right)<=1);
            float actual=.5f*(m.right-m.left);
            assert(fabsf(actual-std::copysign(std::min(fabsf(d),1-fabsf(u)),d))<2e-7f);
            worst=std::max(worst,fabsf(.5f*(m.left+m.right)-u));
            if(fabsf(u)>=1)assert(m.left==m.right);
        }
    }
    assert(worst<1e-7f);
    printf("Allocator passed 1002501 drive pairs, largest mean error %.9g\n",worst);
}
// Independent synthetic yaw plant with known unequal gains. A small linear
// pitching plant with alternating nudges supplies balancing excitation.
static void yawTest(float b){
    TwoWheelPayload c,mirror;
    float w=0,psi=0,effort=0,turn=0;
    float pitch=.05f,v=0,speed=0,x=0;
    for(int i=0;i<1600;++i){
        if(i%200==100) v+=(i%400==100 ? .20f : -.20f);
        auto m=c.update(pitch,v,speed,x,w,psi);
        auto r=mirror.update(pitch,v,speed,x,-w,-psi);
        assert(fabsf(r.right-m.left)<1e-6f && fabsf(r.left-m.right)<1e-6f);
        assert(fabsf(c.mismatch()+mirror.mismatch())<1e-6f);
        effort+=.18f*(m.common-effort);
        turn+=.18f*(.5f*(m.right-m.left)-turn);
        v+=.005f*(39.24f*pitch-44.f*effort);
        pitch+=.005f*v;
        speed+=.005f*11.f*effort;
        x+=.005f*speed;
        assert(fabsf(pitch)<.1f);
        w+=.005f*62.f*(turn-effort*b);
        psi+=.005f*w;
    }
    printf("Synthetic mismatch %+.4f, estimated %+.4f, gains L %.2f R %.2f\n",
           b,c.mismatch(),c.leftGain(),c.rightGain());
    assert(fabsf(c.mismatch()-b)<.012f);
    assert(fabsf(c.leftGain()-31*(1+b))<5 && fabsf(c.rightGain()-31*(1-b))<5);
    assert(fabsf(psi)<.01f);
    c.reset();
    TwoWheelPayload fresh;
    for(int i=0;i<300;++i){
        auto a=c.update(.01f,0,0,0,.08f,.005f*i*.08f);
        auto m=fresh.update(.01f,0,0,0,.08f,.005f*i*.08f);
        assert(a.left==m.left && a.right==m.right && c.mismatch()==fresh.mismatch());
    }
}
// A static axle with a known balancing lean and no wheel acceleration.
// Reversing the load changes the observer input without giving it a time signal.
static void offsetTest(){
    TwoWheelPayload c;
    for (int i=0;i<2000;++i)c.update(-.07f,0,0,0,0,0);
    assert(fabsf(c.balance.payloadTilt()-.07f)<.001f);
    for (int i=0;i<60;++i)c.update(.06f,0,0,0,0,0);
    assert(c.balance.payloadRate()<0);
    for (int i=0;i<2000;++i)c.update(.06f,0,0,0,0,0);
    assert(fabsf(c.balance.payloadTilt()+.06f)<.001f);
    c.reset();
    assert(c.balance.payloadTilt()==0 && c.balance.payloadRate()==0);
    puts("PASS equivalent tilt convergence, rate reversal and observer reset.");
}
int main(){
    offsetTest();
    allocator();
    yawTest(.09f); yawTest(-.09f); yawTest(0);
    TwoWheelPayload q;
    for(int i=0;i<4000;++i){
        auto m=q.update(0,0,0,0,0,0);
        assert(m.left==0 && m.right==0 && q.mismatch()==0);
    }
    puts("PASS mirror symmetry, reset, quiescent input, mismatch sign and magnitude.");
}
