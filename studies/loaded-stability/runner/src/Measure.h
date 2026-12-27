#pragma once
#include "Capacity.h"
namespace tw {
// Two paired motion summaries. Each pair is front minus back, divided by two.
// The last second is averaged separately to estimate the equilibrium angle.
struct Motion {
    struct Point {float angle,gravity,travel;};
    Point p[3]={};
    float tail=0;
};
struct Window {
    float initial=0,delta=0,integral=0,gravity=0,previous=0;
    float peakX=0,peakW=0,peakV=0,peakAngle=0,lastX=0,lastW=0,lastV=0,mean=0,variance=0,prevMean=0;
    uint16_t limited=0;
    static void peak(float &a,float u){ if(fabsf(u)>a)a=fabsf(u); }
    void sample(Motion& m,int8_t sign,uint16_t i,float t,float w,float v,float x,float u,uint16_t end){
        peak(peakX,x);peak(peakW,w);peak(peakV,v);peak(peakAngle,t);
        if(fabsf(u)>.80f)++limited;
        if(i<=56){
            if(i==0){initial=t;}
            else{
                delta+=(w+previous)*.0025f;
                gravity+=(integral+.5f*(initial+delta))*(9.81f*.005f*.005f);
                integral+=initial+delta;
                if(i==20||i==36||i==56){
                    Motion::Point& a=m.p[i==20?0:(i==36?1:2)];
                    float f=.5f*sign;
                    a.angle+=f*delta;a.gravity+=f*gravity;a.travel+=f*x;
                }
            }
            previous=w;
        }
        if(i>=end-400&&i<end-200)prevMean+=t;
        if(i>=end-200){
            mean+=t; variance+=t*t;lastX+=x*x;lastV+=v*v;lastW+=w*w;
            if(i==end-1)m.tail+=mean*.0025f;
        }
    }
};
struct Readings {
    float length,q,radius;
    static constexpr uint8_t count=22;
    void features(const Motion& a,const Motion& b,float* x)const{
        const float L=length,r=radius,alpha=L/(L+1.65f*r);
        x[0]=q;x[1]=L;x[2]=r/L;x[3]=alpha;
        const float inv=1.f/L;
        for(int i=0;i<3;i++){
            const auto &e=a.p[i],&l=b.p[i];
            float base=(e.travel-alpha*e.gravity)*inv;
            float test=(l.travel-alpha*l.gravity)*inv;
            float* f=x+4+i*6;
            f[0]=e.angle;f[1]=base;f[2]=l.angle;f[3]=test;
            f[4]=(test*l.angle*(-1.f)-base*e.angle*(-1.f))/(q*(e.angle*e.angle+.0003f));
            f[5]=((test+l.angle)-(base+e.angle))/(q*(.012f+fabsf(e.angle)));
        }
    }
};
}
