#pragma once
#include "Calibrate.h"
#include "Qualify.h"
#include "Lite.h"
namespace tw {
// Supervised commissioning for Lite. The caller controls physical support,
// emergency cutoff and a separate enable line. Construct once per attempt.
// Supply a fresh IMU/encoder origin and clear motor history for each start.
class Commission {
public:
    enum Stage : uint8_t { WaitFit, Fit, WaitFront, Front, WaitBack, Back, Done, Failed };
    struct Output {float left,right;};
private:
    Calibration cal;
    Qualification gate{Profile{}};
    Profile candidate{};
    Lite drive;
    Release release;
    Stage state=WaitFit;
public:
    Stage stage() const {return state;}
    bool running() const {return state==Fit || state==Front || state==Back;}
    void abort(){state=Failed;}
    // Only call on a deliberate supervised release, with cutoff enabled.
    bool arm(Stage requested){
        if((state==WaitFit && requested==Fit) ||
           (state==WaitFront && requested==Front) ||
           (state==WaitBack && requested==Back)){
            if(requested!=Fit){
                release=Release();
                if(!drive.begin(candidate)){abort();return false;}
            }
            state=requested;
            return true;
        }
        abort();return false;
    }
    Output tick(float pitch,float rate,float v,float x,float z,float yaw,bool healthy){
        if(!healthy){abort();return {};}
        if(!running())return {};
        if(!(fabsf(pitch)<.52f && fabsf(x)<.75f && isfinite(rate) &&
             isfinite(v) && isfinite(z) && isfinite(yaw))){abort();return {};}
        if(state==Fit){
            auto m=cal.update(pitch,rate,v,x,z,yaw);
            if(cal.ticks==2000){
                if(cal.finish(candidate)!=Calibration::Ready){abort();return {};}
                gate=Qualification(candidate);state=WaitFront;
                return {};
            }
            return {m.left,m.right};
        }
        auto m=drive.update(pitch,rate,v,x,z,yaw);
        release.observe(pitch,rate,v,x,drive.warning());
        int sign=state==Front?1:-1;
        if(release.fault || release.sign!=sign){abort();return {};}
        if(release.ticks==1200){
            if(!gate.record(release,sign)){abort();return {};}
            state=state==Front?WaitBack:Done;
            return {};
        }
        return {m.left,m.right};
    }
    bool publish(Profile& out) const {
        out={};
        return state==Done && gate.publish(out);
    }
};
}
