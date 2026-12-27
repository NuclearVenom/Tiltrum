#include "src/TwoWheelLoad.h"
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
            auto m=TwoWheelLoad::allocate(u,d);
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
    TwoWheelLoad c,mirror;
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
    TwoWheelLoad fresh;
    for(int i=0;i<300;++i){
        auto a=c.update(.01f,0,0,0,.08f,.005f*i*.08f);
        auto m=fresh.update(.01f,0,0,0,.08f,.005f*i*.08f);
        assert(a.left==m.left && a.right==m.right && c.mismatch()==fresh.mismatch());
    }
}
// A static axle with a known balancing lean and no wheel acceleration.
// Reversing the load changes the observer input without giving it a time signal.
static void offsetTest(){
    TwoWheelLoad c;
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
// Saturated requests expose the startup ramp. Outward pitch should unlock
// more effort than an equal inward rate. A synthetic wheel jump exercises
// the slip guard separately from the quiescent encoder case.
static void tractionTest(){
    for (float sign : {-1.f, 1.f}){
        TwoWheelLoad falling,returning;
        for(int tick=0;tick<5;++tick){
            float u=sign*falling.update(.23f*sign,.10f*sign,0,0,0,0).common;
            float v=sign*returning.update(.23f*sign,-.10f*sign,0,0,0,0).common;
            assert(fabsf(v-(.2f+.045f*tick))<1e-5f);
            if(tick<2)assert(u==v);
            else assert(u>v+.3f);
        }
        for(int tick=0;tick<25;++tick)falling.update(0,0,0,0,0,0);
        assert(falling.slipIndicator()==0);
        auto spike=falling.update(.15f*sign,0,.25f*sign,0,0,.09f*sign);
        assert(falling.slipIndicator()==1 && fabsf(spike.common)<=.10001f);
        assert(spike.left==spike.right);
        for(int tick=0;tick<120;++tick)falling.update(0,0,0,0,0,.09f*sign);
        assert(falling.slipIndicator()<.01f);
        falling.reset();
        assert(falling.slipIndicator()==0);
        assert(fabsf(falling.update(.2f,0,0,0,0,0).common-.2f)<1e-6f);
    }
    puts("PASS startup ramp, faster release during outward lean, asymmetric slip response and reset.");
}
static void weakTest(){
    // Isolate the recovery term from the observer and the pitch predictor.
    wheel_recovery_detail::Recovery weak, strong;
    weak.response=8; strong.response=60;
    weak.length=strong.length=.25f;
    for(auto c : {&weak,&strong}){
        c->stiffness=10;
        c->mode=2;
        c->pressure=1;
        for(int i=0;i<50;++i)c->payload(.04f,0,0,0,0,0);
    }
    assert(weak.weakDrive>.99f && strong.weakDrive==0);
    assert(weak.assist>0 && strong.assist==0);
    weak.payload(0,0,0,.30f,0,0);
    assert(weak.assist<0);
    puts("PASS weak-drive scheduling, forward pitch support and position relief.");
}
int main(){
    weakTest();
    tractionTest();
    offsetTest();
    allocator();
    yawTest(.09f); yawTest(-.09f); yawTest(0);
    TwoWheelLoad q;
    for(int i=0;i<4000;++i){
        auto m=q.update(0,0,0,0,0,0);
        assert(m.left==0 && m.right==0 && q.mismatch()==0);
    }
    puts("PASS mirror symmetry, reset, quiescent input, mismatch sign and magnitude.");
}
