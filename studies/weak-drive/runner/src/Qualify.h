#pragma once
#include "Balance.h"
namespace tw {
// One fresh, supported release per direction. 1200 fused samples at 200 Hz.
// Starts and stops are supervised by the caller. The motor interlock must
// immediately disarm on sensor loss, an unsafe pose or a timing fault.
struct Release {
    uint16_t ticks=0;
    int8_t sign=0;
    bool fault=false;
    float angle=0,rate=0,speed=0,position=0;
    void observe(float pitch,float gyro,float v,float x,bool alarm){
        if(!ticks){
            if(fabsf(pitch)>=.03491f && fabsf(pitch)<=.096f) sign=pitch>0?1:-1;
            else fault=true;
        }
        if(!(fabsf(pitch)<.35f && fabsf(x)<.50f && fabsf(v)<2.5f &&
            fabsf(gyro)<8.f) || ticks>=1200)fault=true;
        if(ticks>=1000){
            angle+=pitch*pitch;rate+=gyro*gyro;speed+=v*v;position+=x*x;
            if(alarm)fault=true;
        }
        if(ticks<1200)++ticks;
    }
    bool passed(int direction) const {
        return (direction==1 || direction==-1) && ticks==1200 && sign==direction && !fault
          && angle<200*.035f*.035f && rate<200*.12f*.12f &&
             speed<200*.08f*.08f && position<200*.10f*.10f;
    }
};
// Bind both independent trials to one immutable candidate and firmware mode.
// Use a new instance whenever either changes. Failure is sticky.
class Qualification {
    Profile p;
    uint8_t mask=0;
    bool fault=false;
public:
    explicit Qualification(const Profile& proposed):p(proposed){}
    bool record(const Release& r,int direction){
        if(!r.passed(direction))fault=true;
        else mask|=(direction>0?1:2);
        return !fault;
    }
    bool publish(Profile& out) const {
        out={};
        if(!p.valid() || fault || mask!=3)return false;
        out=p;
        return true;
    }
};
}
