#pragma once
#include <math.h>
#include <stdint.h>
namespace tw {
// Observer only. Called at 200 Hz during each unloaded qualification release.
struct Evidence {
    float x=0, v=0, w=0, z=0, angle=0, reserve=1;
    float work=0, damping=0, rate=0, speed=0, response=0, late=0;
    uint16_t saturated=0;
    static void peak(float &a,float b){if(b>a)a=b;}
    void sample(uint16_t i,float t,float omega,float speedIn,float pos,float yawRate,
                float effort,float margin,float b){
        peak(x,fabsf(pos));peak(v,fabsf(speedIn));peak(w,fabsf(omega));peak(z,fabsf(yawRate));
        if(i>60)peak(angle,fabsf(t));
        if(margin<reserve)reserve=margin;
        if(fabsf(effort)>.80f)++saturated;
        if(i<100)work+=fabsf(effort);
        if(i<24){damping+=fabsf(effort);rate+=fabsf(omega);speed+=fabsf(speedIn);}
        if(i==119)response=b;
        if(i>=800)late+=fabsf(effort);
    }
};
struct Features {
    enum {N=16};
    uint16_t q[N];
    static float high(float a,float b){return a>b?a:b;}
    static uint16_t enc(float x){return !(x>0)?0:x>65534.f?65535:uint16_t(x+.5f);}
    void compose(const Evidence& a,const Evidence& b,float length){
        q[0]=enc(length*1000.f);
        q[1]=enc(high(a.x,b.x)*10000.f); q[2]=enc(high(a.v,b.v)*1000.f);
        q[3]=enc(high(a.w,b.w)*1000.f); q[4]=enc(high(a.z,b.z)*1000.f);
        q[5]=enc(high(a.angle,b.angle)*10000.f);
        q[6]=enc((4.f+high(-a.reserve,-b.reserve))*1000.f);
        q[7]=enc((a.work+b.work)*100.f);q[8]=enc((a.damping+b.damping)*100.f);
        q[9]=enc((a.rate+b.rate)*100.f);q[10]=enc((a.speed+b.speed)*100.f);
        q[11]=enc((a.response+b.response)*10.f);q[12]=enc((a.late+b.late)*10.f);
        q[13]=a.saturated+b.saturated;
        // Approximate wheel and body response per unit early command.
        float u=.01f+a.damping+b.damping;
        q[14]=enc((a.speed+b.speed)*10000.f/u);
        q[15]=enc((a.rate+b.rate)*10000.f/u);
    }
};
}
