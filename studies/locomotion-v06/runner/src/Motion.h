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
    // Schedule stop shaping once per profile. No extra fitted values.
    float taper=0,stopGain=0,loadGain=0,loadResidual=0;
    float trendV=0,trendW=0,sillAt=0,approach=0;
    uint8_t brakeFloor=19,maxDecel=0,pulse=0,refractory=0;
    uint16_t horizon=0;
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
        float quick=(.51f-p.metres)*2.8f;
        if(quick>1.f)quick=1.f;
        if(quick<0.f)quick=0.f;
        maxDecel=uint8_t(54.f+34.f*quick);
        taper=.018f+.014f*quick;
        stopGain=.027f+.053f*quick;
        float compact=(.55f-p.metres)*6.f;
        if(compact<0.f)compact=0.f;
        if(compact>1.f)compact=1.f;
        loadGain=.225f+.22f*compact;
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
    void cancelSill(){horizon=0;approach=0;}
    // OPTIONAL. Use once on a verified, clear, straight course. Supply the
    // front edge in the same signed encoder coordinates as x. Never infer
    // traversability from this function. A hint can increase speed.
    bool planSill(float frontMetres,bool verified){
        cancelSill();
        if(!healthy()||!verified||braking||!(frontMetres>0.f&&frontMetres<200.f))return false;
        sillAt=frontMetres;horizon=1600;return true;
    }
    void brake(){wishV=wishW=0;braking=true;age=0;cancelSill();}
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
        // Limit the initial slope, then taper as the reference nears zero.
        int16_t brakeDelta=maxDecel;
        if(stop){
            int16_t step=1+int16_t(mag(vel)*taper);
            // Pick once at onset. Short requests end promptly, longer
            // ones get a smoother tail, and no reference crawls forever.
            if(state!=Expired && state!=Braking)
                brakeFloor=mag(vel)<=983?19:mag(vel)>3686?9:6;
            if(step<brakeFloor)step=brakeFloor;
            if(step<brakeDelta)brakeDelta=step;
            cancelSill();
        }
        const int16_t av=stop?brakeDelta:(stressed?10:weak?17:25);
        const int16_t aw=stop?182:(stressed?54:weak?94:130);
        int16_t old=vel,oldW=omega;
        vel=slew(vel,vTarget,av);omega=slew(omega,wTarget,aw);
        float ex=x-path,ey=yaw-head;
        if(fabsf(ex)>.38f){ex=ex>0?.38f:-.38f;path=x-ex;}
        if(fabsf(ey)>.72f){ey=ey>0?.72f:-.72f;head=yaw-ey;}
        // Limit target drift during the brake transient.
        path+=(int32_t(vel)+old)*(.0025f/8192)*(stop?.61f:1.f);
        head+=(int32_t(omega)+oldW)*(.0025f/8192);
        // Filter acceleration demand and compensate tilt-sensor lag. Only
        // the tracking path receives the assist, not the drive identification.
        float change=(vel-old)*(200.f/8192.f);
        accel+=(change-accel)*(.005f/.12f);
        float desired=vel/8192.f;
        low+=(desired-low)*(.005f/1.5f);
        float help=-(stop?stopGain:.057f)*accel+.065f*(desired-low)
                    +.035f*(v-desired)+(stop?-.117f:-.016f)*ex;
        // Filter the 30 ms acceleration/gyro innovation. This responds to a
        // moving load before the equilibrium integrator catches up. Limit it
        // since grade and inertial-sensor errors can create similar residuals.
        loadResidual+=.02f*(drive.untrimmedTiltQ()/8192.f-loadResidual);
        float correction=loadGain*loadResidual;
        if(correction>.04f)correction=.04f;
        if(correction<-.04f)correction=-.04f;
        help+=correction;
        // Coincident wheel slowdown and forward pitch-rate rise. At most
        // 35 ms of assistance per 400 ms. Balance allocation still applies.
        float dir=desired>=0?1.f:-1.f;
        float fall=dir*(trendV-v),rise=dir*(w-trendW);
        trendV+=.065f*(v-trendV);
        trendW+=.065f*(w-trendW);
        if(refractory)--refractory;
        if(!stop&&!refractory&&fabsf(desired)>.12f&&dir*trendV>.095f&&mag(omega)<2500&&
           fall>.025f&&rise>.13f&&dir*w>.04f&&dir*th>-.10f&&margin>1000){
            pulse=7;refractory=80;
        }
        if(stop||dir*w<-.10f||dir*v>fabsf(desired)+.15f)pulse=0;
        if(pulse){--pulse;help+=.027f*dir;}
        // One-use approach assistance. Decay after the front edge, cancel
        // on braking, turns, reversal, expiry or a missed travel window.
        if(horizon){
            float gap=sillAt-x;
            if(!--horizon || gap<-.15f || wishV<0 || mag(wishW)>1638 || wishV>2458){
                cancelSill();
            }else{
                bool active=desired>.14f && gap<.32f && gap>.03f && !stressed;
                approach+=((active?.04f:0.f)-approach)*(active?.04f:.05f);
                if(!stressed)help-=approach;
            }
        }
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
