#pragma once
#include "Single.h"
namespace tw {
// 200 Hz, SI units. Keep the mounting and motor polarity used at commissioning.
// Use unwrapped wheel travel and differential angle relative to this start.
class MotionDrive {
public:
    enum Status:uint8_t {Off,Tracking,Braking,Expired,Restricted,Fault};
    struct Output{float left,right;bool limited;};
private:
    Lite drive;
    float path=0,head=0;
    int16_t wishV=0,wishW=0,vel=0,omega=0,scale=8192,friction=0;
    float low=0, accel=0;
    int16_t lastRate=0,effort=0;
    int32_t sumD=0,sumZ=0,lagD=0,trim=0,coeff=0;
    uint8_t age=255,phase=0,hold=0;
    bool braking=false;
    Status state=Off;
    static int32_t mag(int32_t v){return v<0?-v:v;}
    static int32_t clip(int32_t a,int32_t b){return a>b?b:(a< -b?-b:a);}
    static int16_t slew(int16_t a,int16_t b,int16_t step){return a+clip(int32_t(b)-a,step);}
    static int16_t q(float a){return Lite::quantize(a);}
    void adapt(int16_t z,int16_t d,int16_t yawErr,bool limited){
        // Identify differential acceleration response on 40 ms windows.
        lagD+=(int32_t(d)-lagD)>>2;
        sumZ+=z;sumD+=lagD;
        if(++phase==8){
            int16_t rate=sumZ>>3;
            int32_t change=int32_t(rate)-lastRate;
            int32_t u=sumD>>3;
            if(!limited && drive.slipQ()<900 && mag(u)>145 && mag(change)>130 && u*change>0){
                int32_t gain=clip(25*change/u,300);
                if(gain>8){
                    coeff+=(gain*256-coeff)>>3;
                    int32_t suggest=8192L*110*256/(coeff+48*256);
                    if(suggest<4200)suggest=4200;
                    if(suggest>13000)suggest=13000;
                    scale+=(suggest-scale)>>2;
                }
            }
            // Bounded heading integral learns steady steering effort.
            if(!limited&&drive.slipQ()<900)trim=clip(trim-clip(yawErr,1600),48000);
            friction=trim>>6;
            lastRate=rate;sumZ=0;sumD=0;phase=0;
        }
    }
public:
    bool begin(Length p){
        *this=MotionDrive();
        if(!p.valid()||!drive.begin(p.expand())){state=Fault;return false;}
        coeff=62*256; state=Expired;return true;
    }
    Status status()const{return state;}
    bool healthy()const{return state!=Off&&state!=Fault;}
    void disarm(){state=Off;}
    void abort(){state=Fault;}
    // Refresh within 150 ms. A lost command brakes without switching off balance.
    bool request(float mps,float radiansPerSec){
        if(!healthy())return false;
        if(!(fabsf(mps)<=.65f && fabsf(radiansPerSec)<=2.0f)){brake();return false;}
        wishV=q(mps);wishW=q(radiansPerSec);
        braking=false;age=0;return true;
    }
    void brake(){wishV=wishW=0;braking=true;age=0;}
    float referenceVelocity()const{return vel/8192.f;}
    float referenceTurn()const{return omega/8192.f;}
    float steeringGain()const{return scale/8192.f;}
    float reserve()const{return drive.driveMargin();}
    bool warning()const{return drive.warning();}
    Output tick(float th,float w,float v,float x,float z,float yaw,bool ok){
        if(!healthy())return {};
        if(!ok || !(fabsf(th)<.52f&&fabsf(w)<9&&fabsf(v)<2.5f&&fabsf(x)<200&&fabsf(z)<8&&fabsf(yaw)<400)){
            abort();return {};
        }
        bool stale=age>=30;if(age<255)++age;
        const bool stop=stale||braking;
        const int16_t margin=drive.marginQ();
        if(drive.warning()||margin< -2400||fabsf(th)>.23f||drive.slipQ()>4300)hold=36;
        else if(hold)--hold;
        bool stressed=hold||margin<1050||effort>6350||drive.slipQ()>1550;
        int16_t vMax=hold?0:stressed?1920:5325;
        // Keep longitudinal and differential speeds inside a combined budget.
        int16_t vTarget=stop?0:clip(wishV,vMax);
        int16_t wMax=hold?0:stressed?5300:16384;
        int32_t room=6554L-mag(vTarget);
        if(5*room<wMax)wMax=5*room;
        int16_t wTarget=stop?0:clip(wishW,wMax);
        bool weak=drive.responseQ()<1100;
        // Q13 reference changes per 5 ms. Brake ramps give balance priority.
        const int16_t brakeDelta=50;
        const int16_t av=stop?brakeDelta:(stressed?10:weak?17:25);
        const int16_t aw=stop?182:(stressed?54:weak?94:130);
        int16_t old=vel,oldW=omega;
        vel=slew(vel,vTarget,av);omega=slew(omega,wTarget,aw);
        float ex=x-path,ey=yaw-head;
        if(fabsf(ex)>.38f){ex=ex>0?.38f:-.38f;path=x-ex;}
        if(fabsf(ey)>.72f){ey=ey>0?.72f:-.72f;head=yaw-ey;}
        path+=(int32_t(vel)+old)*(.0025f/8192);
        head+=(int32_t(omega)+oldW)*(.0025f/8192);
        // Filter acceleration demand and compensate tilt-sensor lag. Only
        // the tracking path receives the assist, not the drive identification.
        float change=(vel-old)*(200.f/8192.f);
        accel+=(change-accel)*(.005f/.105f);
        float desired=vel/8192.f;
        low+=(desired-low)*(.005f/1.5f);
        float help=-(stop?.048f:.095f)*accel+.065f*(desired-low)
                    +(stop?.045f:.026f)*(v-desired)+(stop?-.06f:-.022f)*ex;
        if(help>.16f)help=.16f;
        if(help<-.16f)help=-.16f;
        int16_t ff=friction+(omega>>6);
        auto p=drive.follow(q(th),q(w),q(v-vel/8192.f),q(ex),q(z-omega/8192.f),q(ey),vel,ff,scale,q(help));
        int16_t turn=(int32_t(p.right)-p.left)/2;
        adapt(q(z),turn,q(ey),p.limited);
        effort=mag(p.common);
        bool reduced=stressed||p.limited||(!stop&&(vTarget!=wishV||wTarget!=wishW));
        state=braking?Braking:stale?Expired:reduced?Restricted:Tracking;
        return {p.left/8192.f,p.right/8192.f,reduced};
    }
};
}
