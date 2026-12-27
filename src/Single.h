#pragma once
#include "Calibrate.h"
#include "Qualify.h"
#include "Lite.h"
namespace tw {
// The application retains only one fitted float. The ability to adapt the
// effective drive response in Lite begins anew at each restart.
class SingleDrive:public Lite {
public:
    bool begin(Length length){return Lite::begin(length.expand());}
};
// Supervised, one-shot commissioning. After an abort use a fresh instance.
// Disarm and support the chassis between all three releases. Sensor faults,
// stale ticks and the emergency stop must also cut motor power externally.
class SingleCommission {
public:
    enum Stage:uint8_t {WaitFit,Fit,WaitFront,Front,WaitBack,Back,Done,Failed};
    struct Output{float left,right;};
private:
    Stage state=WaitFit;
    SingleFit fit;
    Length candidate{};
    SingleDrive drive;
    Release release;
public:
    bool recoveryActive() const{return state==Fit && fit.rescueTick;}
    bool recoveryUsed() const{return fit.rescueTick!=0;}
    Stage stage() const{return state;}
    bool running() const{return state==Fit||state==Front||state==Back;}
    void abort(){state=Failed;}
    bool arm(Stage next){
        if(state==WaitFit && next==Fit){state=Fit;return true;}
        if((state==WaitFront && next==Front)||(state==WaitBack && next==Back)){
            release=Release{};
            if(drive.begin(candidate)){state=next;return true;}
        }
        abort();return false;
    }
    Output tick(float th,float w,float v,float x,float z,float yaw,bool healthy){
        if(!healthy){abort();return {};}
        if(!running())return {};
        if(state==Fit){
            auto m=fit.update(th,w,v,x,z,yaw);
            if(fit.tripped){abort();return {};}
            if(fit.ticks==2000){
                state=fit.finish(candidate)==SingleFit::Ready?WaitFront:Failed;
                return {};
            }
            return {m.left,m.right};
        }
        if(!(fabsf(th)<.52f && fabsf(x)<.75f && isfinite(w) && isfinite(v)
             && isfinite(z) && isfinite(yaw))){abort();return {};}
        auto m=drive.update(th,w,v,x,z,yaw);
        int direction=state==Front?1:-1;
        release.observe(th,w,v,x,drive.warning());
        if(release.fault || release.sign!=direction){abort();return {};}
        if(release.ticks==1200){
            if(!release.passed(direction))abort();
            else state=state==Front?WaitBack:Done;
            return {};
        }
        return {m.left,m.right};
    }
    bool publish(Length& out) const{
        out={};
        if(state!=Done || !candidate.valid())return false;
        out=candidate;return true;
    }
};
}
