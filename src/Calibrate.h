#pragma once
#include "Balance.h"
namespace tw {
// Use only filtered IMU and encoder data. 2000 samples at 200 Hz.
// A quiet final window and limited estimate drift are practical checks,
// not a claim that all four physical responses are identifiable.
template<Mode policy> struct Fit {
    Controller<policy> robot;
    uint16_t ticks=0;
    uint16_t excited=0, steering=0;
    bool probing=true;
    bool settling=true;
    float commonMax=.13f, turnMax=.028f;
    bool targeted=true;
    bool pulse=false;
    uint8_t phase=0,burst=0;
    Profile snapshot={};
    float sumAngle=0,sumRate=0,sumSpeed=0,sumDistance=0;
    bool alarm=false, unsafe=false;
    typedef typename Controller<policy>::Motors Motors;
    Motors update(float pitch,float rate,float speed,float distance,float gyroZ,float encYaw){
        float probe=0, turn=0;
        // Four alternating common-drive pulses and four differential pulses.
        // Each probe consists of equal and opposite lobes separated from
        // the next probe by 440 ms of normal control. Abort a burst on motion.
        if(probing && ticks>=300 && ticks<1100){
            if(phase==0){
                pulse=!targeted || ((burst&1) ? robot.yawUpdates()<16 : robot.balance.updates()<12);
            }
            if(policy==LengthOnly && (burst&1))pulse=false;
            if(unsafe || !(fabsf(pitch)<.045f && fabsf(rate)<.45f &&
               fabsf(speed)<.16f && fabsf(distance)<.16f && fabsf(gyroZ)<.45f &&
               robot.slipIndicator()<.1f && robot.balance.margin()>.45f))pulse=false;
            if(pulse && phase<12){
                float dir=((burst&2)!=0) != (phase>=6) ? -1.f:1.f;
                if(burst&1){turn=dir*turnMax;++steering;}
                else {probe=dir*commonMax;++excited;}
            }
            if(++phase==100){phase=0;++burst;}
        }
        if(ticks==1100 && settling)robot.balance.suppressChatter(true);
        Motors m=robot.update(pitch,rate,speed,distance,gyroZ,encYaw,probe,turn);
        ++ticks;
        if(!(fabsf(pitch)<.52f && fabsf(distance)<.75f)) unsafe=true;
        if(ticks==1600) snapshot=robot.profile();
        if(ticks>1600){
            sumAngle+=pitch*pitch;
            sumRate+=rate*rate;
            sumSpeed+=speed*speed;
            sumDistance+=distance*distance;
            alarm=alarm || robot.balance.warning();
        }
        return m;
    }
    enum Status {Ready=0, Incomplete=1, Unsafe=2, Unsettled=3, NoExcitation=4, Drift=5};
    Status finish(Profile& out) const {
        out={};
        if(ticks!=2000)return Incomplete;
        Profile p=robot.profile();
        if(unsafe || alarm || !p.valid())return Unsafe;
        if(!(sumAngle<=400*.05f*.05f && sumRate<=400*.12f*.12f &&
             sumSpeed<=400*.10f*.10f && sumDistance<=400*.12f*.12f))return Unsettled;
        if(robot.balance.updates()<2)return NoExcitation;
        if(fabsf(snapshot.length-p.length)>.25f*p.length ||
           fabsf(snapshot.response-p.response)>.25f*p.response ||
           fabsf(snapshot.mismatch-p.mismatch)>.04f ||
           fabsf(snapshot.yawGain-p.yawGain)>.25f*p.yawGain)return Drift;
        out=p;
        return Ready;
    }
};
typedef Fit<Adaptive> Calibration;
struct Length {
    float metres;
    bool valid() const{return metres>=.052f && metres<=1.32f;}
    Profile expand() const {return {metres,44.f,62.f,0.f};}
};
static_assert(sizeof(Length)==4,"single float profile");
#include "FitSettings.inc"
struct LegacyFit:Fit<LengthOnly>{
    LegacyFit(){
        robot.balance.initialize({.30f,fitDrive,62.f,0.f});
        robot.balance.suppressChatter(earlySettle);
    }
    Status finish(Length &out) const {
        Profile p={};
        Status status=Fit<LengthOnly>::finish(p);
        out.metres=status==Ready?p.length:0;
        return status;
    }
};
}
namespace tw {
// This mode changes feedback during the fit only. No additional fitted
// coefficient is created. A stopped fit cannot resume or publish.
struct SingleFit : LegacyFit {
    uint16_t rescueTick=0;
    bool tripped=false;
    Motors update(float pitch,float rate,float speed,float distance,float gyroZ,float encYaw){
        if(tripped)return {};
        if(!(fabsf(pitch)<.19f && fabsf(distance)<.45f &&
             isfinite(rate) && isfinite(speed) && isfinite(gyroZ) && isfinite(encYaw))){
            tripped=true;
            unsafe=true;
            return {};
        }
        if(!rescueTick && fabsf(distance)>.120f && robot.balance.estimatedLength()>.28f){
            rescueTick=ticks+1;
            robot.balance.fallback(rescueDrive);
            probing=false;
        }
        return LegacyFit::update(pitch,rate,speed,distance,gyroZ,encYaw);
    }
    Status finish(Length& out) const{
        if(tripped){out={};return Unsafe;}
        return LegacyFit::finish(out);
    }
};
}
