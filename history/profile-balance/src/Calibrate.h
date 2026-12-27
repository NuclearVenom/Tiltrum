#pragma once
#include "Balance.h"
namespace tw {
// Use only filtered IMU and encoder data. 2000 samples at 200 Hz.
// A quiet final window and limited estimate drift are practical checks,
// not a claim that all four physical responses are identifiable.
struct Calibration {
    Controller<Adaptive> robot;
    uint16_t ticks=0;
    Profile snapshot={};
    float sumAngle=0,sumRate=0,sumSpeed=0,sumDistance=0;
    bool alarm=false, unsafe=false;
    typedef Controller<Adaptive>::Motors Motors;
    Motors update(float pitch,float rate,float speed,float distance,float gyroZ,float encYaw){
        Motors m=robot.update(pitch,rate,speed,distance,gyroZ,encYaw);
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
}
