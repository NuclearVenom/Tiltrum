#pragma once
#include <math.h>
#include "predictive.hpp"

struct Recovery: Predictive {
    float slow=0;
    float margin=1.f, needed=0, authority=1.f, mismatch=0, pressure=0;
    uint8_t over=0;
    bool warning=false;
    float recover(float th,float w,float v,float x,bool enable=true,bool gear=true){
        const float settings[14]={
            12.934516986f, 0.702132948f, 0.090457502f, 1.702627579f, 0.048857414f, 0.163247000f, 0.418920925f,
            0.902133800f, 0.302116888f, -0.015271317f, -0.145625087f, 0.060405207f, 0.572330530f, -0.262042137f
        };
        return adjust(th,w,v,x,settings,enable,gear);
    }
    float adjust(float th,float w,float v,float x,const float* k,bool enable=true,bool gear=true){
        float old_v=vo, old_rate=wo;
        prepare(th,w,v,x);
        float B=response,L=length;
        // For rolling, changes in encoder velocity and filtered gyro approximately cancel
        // after gravity compensation. Inconsistency can indicate wheelspin or a shove.
        if(count==0){
            float residual=(v-old_v)+L*(wo-old_rate)-.205f*(th+offset);
            mismatch=clip(.68f*mismatch+2.f*(mag(residual)-.045f),0,.48f);
        }
        // Divergent pitch mode. Project to the point where the new command acts.
        float a=22.f/L;
        float rate=sqrtf(a);
        float e=th+offset+.045f*v;
        float d=.6f*a*e+.4f*B*free_load;
        float H=.019f+.006f*(1.f-play*((d+rate*w)>=0?1.f:-1.f));
        float change=H*(d-B*lag);
        needed=(d+a*H*(w+.5f*change)+rate*(w+change))/B;
        float dir=needed>=0?1.f:-1.f;
        authority=clip(.91f-.35f*dir*(v+H*L*B*lag),.21f,1.f)*(1.f-mismatch);
        margin=authority-mag(needed);
        // Require 16 negative samples. Clear with hysteresis.
        if(margin<0) { if(over<16) ++over; if(over==16) warning=true; }
        else {over=0; if(margin>.15f)warning=false;}
        // The warning is advisory. Gradually change the feedback before
        // reserve runs out, and let the existing predictor enforce its limits.
        if(enable){
            float weak=clip((k[0]-B*L)*.10f,0,1);
            float motion=v+k[7]*L*w;
            float impulse=motion-slow;
            slow+=k[4]*impulse;
            float risk=clip((k[1]+k[2]*weak+k[3]*mag(impulse)-margin)*3.f,0,1);
            pressure+=(risk>pressure ? .65f : .09f)*(risk-pressure);
            float fraction=pressure*clip(k[5]+k[6]*weak,0,1);
            float lean=th+offset;
            float correct=(k[8]*lean+k[9]*w+k[10]*impulse+k[11]*x);
            demand+=fraction*(stiffness*correct+k[12]*free_load+k[13]*needed);
        }
        return configured(th,w,v,x,true,gear,false);
    }
};
