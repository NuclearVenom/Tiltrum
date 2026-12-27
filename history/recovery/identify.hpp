#pragma once
#include <stdint.h>
// Online identification from normal balancing motion. SI units, 200 Hz.
// Pass false as the optional final argument to hold the estimates fixed.
// Construct a new instance while stationary for each independent balancing run.
// Inputs in radians, rad/s, m/s and meters. Positive pitch tips forward.
// Output is normalized torque in [-1,1]. No hardware interlocks or PWM mapping.
struct Adaptive {
    float demand=0, stiffness=0, inner_time=0, tracking=0;
    float length=.30f,response=44.f,scale=1,offset=0;
    float ww=.016f,wv=.0048f,uu=.00013f,uw=.00572f;
    float prev=0,wsum=0,usum=0,wo=0,vo=0,uo=0,lag=0;
    float integral=0,guard=1;
    uint16_t updates=0;
    uint8_t count=0,age=255,rev=0;
    int8_t sign=0;
    static float clip(float a,float l,float h){return a<l?l:a>h?h:a;}
    static float mag(float x){return x<0?-x:x;}
    void observe(float th,float w,float v) {
        // Mean gyro and measured encoder velocity are centered 15 ms before now.
        // Approximate electrical + command lag by a 20 ms first order filter.
        lag+=.20f*(prev-lag);
        usum+=lag; wsum+=w;
        if(++count<6) return;
        count=0;
        float wc=wsum*(1.f/6),uc=usum*(1.f/6);
        float dw=wc-wo,dv=v-vo,du=.015f*(uc+uo);
        wo=wc;vo=v;uo=uc;wsum=usum=0;
        // Gate and downweight outliers, with separate fading statistics for each fit.
        if(mag(dw)>.038f && mag(dw)<4.f && mag(dv)<1.35f){
            float y=.205f*(th+offset)-dv;
            if(dw*y>0){
                float wt=1.f/(.04f+dw*dw);
                ww=.96f*ww+wt*dw*dw; wv=.96f*wv+wt*dw*y;
                length=clip(wv/ww,.052f,1.32f);
            }
            if(mag(du)>.002f && -dw*du>0){
                float wt=1.f/(1.f+5000.f*du*du);
                uu=.94f*uu+wt*du*du;
                uw=.94f*uw-wt*du*dw;
                response=clip(uw/uu,4.f,320.f);
                ++updates;
            }
        }
    }
    float update(float th,float w,float v,float x, bool learning=true) {
        const float settings[14]={
            11.361432f, 15.0237807f, 0.290728781f, 0.0722783996f,
            0.880492086f, 0.0379189619f, 0.252027786f, 0.126046493f,
            0.236719511f, 0.0407424236f, -0.0174994733f, 0.095735722f,
            0.434958973f, 0.250255516f
        };
        return step(th,w,v,x,settings,learning);
    }
    float step(float th,float w,float v,float x,const float* k,bool learning) {
        if(learning) observe(th,w,v);
        if(age<255) ++age;
        int d=(prev>.28f)-(prev<-.28f);
        if(d && d!=sign){
            rev=age<23?rev+1:0;
            age=0;sign=d;
            if(rev>=3){guard=clip(guard*.74f,.13f,1.f);rev=0;}
        }
        if(age>140) guard+=.0004f*(1.f-guard);
        float z=44.f/(response+8.f);
        // A weak effective angular response calls for more damping and less
        // aggressive position recovery.
        float weak=clip((18.f-response)/14.f,0,1);
        float fast=clip((response-50.f)/100.f,0,1);
        float kp=k[0]+k[1]*z;
        kp*=1.f-fast*float(k[13]);
        float kv=kp*k[2]*(1.f-weak*float(k[10]));
        float damping=kp*(k[3]+k[2]*k[5]+weak*float(k[11]));
        float kd=damping+kv*k[4]*length;
        float kx=kp*k[6]*(1.f-weak*float(k[12])),ki=kp*k[7];
        if(mag(prev)<.98f || prev*x<0)
            integral=clip(integral+.005f*x,-.25f/float(k[7]),.25f/float(k[7]));
        offset=integral*k[7];
        scale=guard;
        // Bound the tracking term separately from pitch damping.
        float term=kd*w+kv*v+kx*x;
        if(k[8]>0) {
            float a=damping;
            float limit=kp*(k[8]+k[9]*clip(.04f*response,0,1));
            term=a*w+clip(term-a*w,-limit,limit);
        }
        demand=guard*(kp*th+term+ki*integral);
        stiffness=guard*kp;
        inner_time=damping/kp;
        tracking=guard*(term-damping*w);
        prev=clip(demand,-1,1);
        return prev;
    }
};
