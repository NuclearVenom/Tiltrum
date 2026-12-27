#pragma once
#include <stdint.h>
#include <math.h>
// 200 Hz, stationary supported start near vertical. Provide fused IMU + encoder inputs.
// Returns left and right normalized torque requests. Positive drives forward.
// The warning is advisory. Provide independent hardware protection and a cutoff.
namespace tw {
enum Mode { Fixed=1, Hybrid=2, Adaptive=3, LengthOnly=4 };
// Canonical export consists only of these four binary32 values, in order.
// Yaw gain is the combined acceleration response to normalized differential drive.
struct Profile {
    float length, response, yawGain, mismatch;
    bool valid() const {
        return length>=.052f && length<=1.32f && response>=4 && response<=320 &&
               yawGain>=30 && yawGain<=240 && mismatch>=-.20f && mismatch<=.20f;
    }
};
static_assert(sizeof(Profile)==16,"Requires four 32-bit floats");
namespace detail {
// The filters and predictor stay live in every mode. Only identification changes.
template<Mode policy> struct Pitch {
    float demand=0, stiffness=0, inner_time=0, tracking=0;
    float length=.30f,response=44.f,scale=1,offset=0;
    float ww=.016f,wv=.0048f,uu=.00013f,uw=.00572f;
    float prev=0,wsum=0,usum=0,wo=0,vo=0,uo=0,lag=0;
    float integral=0,guard=1;
    float activity=0;
    uint8_t quietTicks=0;
    bool suppress=false;
    void suppressChatter(float w,float v,float x,float lean){
        // Back off stiffness only for sustained rate activity close to rest.
        if(!(mag(lean)<.035f && mag(v)<.12f && mag(x)<.15f)){
            quietTicks=0; activity=0;return;
        }
        activity+=w*w;
        if(++quietTicks==60){
            if(activity>.66f && guard>.48f)guard=clip(.85f*guard,.48f,1.f);
            quietTicks=0; activity=0;
        }
    }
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
        if(policy!=Fixed && mag(dw)>.038f && mag(dw)<4.f && mag(dv)<1.35f){
            float y=.205f*(th+offset)-dv;
            if((policy==Adaptive || policy==LengthOnly) && dw*y>0){
                float wt=1.f/(.04f+dw*dw);
                ww=.96f*ww+wt*dw*dw; wv=.96f*wv+wt*dw*y;
                length=clip(wv/ww,.052f,1.32f);
                if(policy==LengthOnly)++updates;
            }
            if(policy!=LengthOnly && mag(du)>.002f && -dw*du>0){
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
        if(suppress)suppressChatter(w,v,x,th+offset);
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

    float old_w=0,free_load=0,play=0,relative=0,forecast=0,limit=1;
    float predict(float th,float w,float v,float x,bool sat=true,bool gear=true) {
        return configured(th,w,v,x,sat,gear,true);
    }
    float configured(float th,float w,float v,float x,bool sat,bool gear,bool fresh){
        const float settings[14]={
            0.0217352265f, 0.0854076308f, 0.805265654f, 0.349218759f,
            0.494496955f, -0.696114342f, 0.782875311f, 0.52457591f,
            0.147678657f, 0.0409441039f, 0.0936152731f, -0.100327479f,
            0.839276798f, 0.252114348f
        };
        return control(th,w,v,x,settings,sat,gear,fresh);
    }
    float control(float th,float w,float v,float x,const float* k,bool sat,bool gear,bool fresh=true){
        if(fresh) prepare(th,w,v,x,k[1]);
        float B=response, K=stiffness, T=inner_time;
        float H=k[0];
        // Nominal torque-speed envelope projected at the end of the horizon.

        float vhat=v+H*length*B*lag;
        float ceiling=clip(.97f-k[3]*vhat,.24f,1.f);
        float floor=-clip(.97f+k[3]*vhat,.24f,1.f);
        float wp=w+H*B*(free_load-lag);
        float C=K*H*(T+.5f*H)*B;
        float lead=demand+K*H*(w+k[5]*v+1.6f*(th+offset))+C*(free_load-lag);
        float direction=lead>=0 ? 1.f:-1.f;
        float approach=clip(direction*relative,0,1);
        float gap=gear ? .5f*(1-direction*clip(play+relative,-1,1)) : 0.f;
        float blend=k[2]*(1-gap*k[8]);
        // Additional angular excursion to stop at the estimated torque limit.
        float reserve=wp>0 ? ceiling-free_load : free_load-floor;
        float stop=.5f*wp*mag(wp)/(B*clip(reserve,.24f,1.4f));
        float weak=clip(1.f-length*B*.125f,0,1);
        float brake=clip(stop,-.15f,.15f);
        float adjusted=lead+K*(k[7]*brake+k[10]*free_load*weak)-weak*k[11]*tracking;
        forecast=(adjusted+C*blend*lag)/(1.f+C*blend);
        limit=forecast>0 ? ceiling : -floor;
        float u=demand;
        if(sat){
            float risk=clip((mag(forecast)-k[4])*2.f,0,1);
            float mixed=k[6]+risk*(1-k[6]);
            u+=mixed*(forecast-demand);
        }
        if(gear){
            // Take up clearance earlier in a reversal. Taper near a moving contact.
            float take=clip(mag(lead)*k[9],0,.25f);
            u+=gap*direction*take-k[13]*approach*direction;
        }
        // Soften the estimated limit to allow for modelling error.
        if(sat) u+=k[12]*(clip(u,floor,ceiling)-u);
        return prev=clip(u,-1,1);
    }
    void prepare(float th,float w,float v,float x,float alpha=.0854076308f) {
        update(th,w,v,x);
        float B=response;
        // Low-pass the inferred external pitch acceleration in units of drive.
        free_load+=alpha*(lag-free_load+200.f*(w-old_w)/B);
        old_w=w;
        free_load=clip(free_load,-1.5f,1.5f);
        // Virtual output clearance, measured in half-gaps. Stop at either flank.
        relative=.5f*relative+.62f*lag;
        play=clip(play+relative,-1,1);
        if(mag(play)>=1.f) relative=0;
    }

    // Load effects appear as a displacement of the equilibrium pitch. The
    // disturbance observer estimates that displacement and its rate in SI units.
    float fastOffset=0,loadTilt=0,loadRate=0,weakDrive=0,assist=0;
    // Bit 0 enables observer compensation. Bit 1 schedules pitch feedback.
    uint8_t mode=3;
    void payload(float th,float w,float v,float x,float dv,float dw){

        if(count==0){
            // Eliminate motor torque using the approximate rolling constraint.
            // Gravity integrated over a 30 ms observation window is ~0.21 m/s.
            float measured=(dv+length*dw)*4.75f-th;
            float innovation=clip(measured-fastOffset,-0.495940607f,0.495940607f);
            fastOffset=clip(fastOffset+0.0394951554f*innovation,-.21f,.21f);
            float step=0.0750077363f*(fastOffset-loadTilt);
            loadTilt+=step;
            loadRate=step*(1.f/.03f);
            float shortage=clip((10.3991019f-length*response)*.14f,0,1);
            weakDrive+=.22f*(shortage-weakDrive);
        }
        float d=loadTilt-offset;
        float rate=clip(loadRate,-.45f,.45f);
        float corr=0;
        if(mode&1){
            corr=(0.15992047f+0.0671827031f*weakDrive)*d+0.0200050936f*rate;
            corr=clip(corr,-.09f,.09f);
        }
        if(mode&2){
            // Release some tracking effort before the motor runs out of reserve.
            float weight=weakDrive*(0.401692547f+(1.f-0.401692547f)*pressure);
            float motion=v+0.997930239f*length*w;
            corr+=weight*(-0.014850897f*motion+0.00211213969f*w-0.0159715474f*x+0.0553386929f*(th+offset));
        }
        if((mode&1) && count==0) integral=clip(integral+0.0101048163f*d,-1.98f,1.98f);
        assist=stiffness*clip(corr,-.16f,.16f);
        demand+=assist;
    }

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
        if(mode) payload(th,w,v,x,v-old_v,wo-old_rate);
        return configured(th,w,v,x,true,gear,false);
    }
};

template<Mode policy> class PitchCore {
    Pitch<policy> state;
public:
    float update(float pitch_rad, float gyro_rad_s, float speed_m_s, float position_m) {
        return state.recover(pitch_rad, gyro_rad_s, speed_m_s, position_m, true);
    }
    void reset(){state=Pitch<policy>();}
    void initialize(const Profile& p){
        state.length=p.length;
        state.response=p.response;
        state.wv=state.ww*p.length;
        state.uw=state.uu*p.response;
    }
    void suppressChatter(bool enable){state.suppress=enable;}
    void fallback(float preset){state.response=preset;}
    uint16_t updates() const {return state.updates;}
    // Equivalent fore-aft balance offset and rate. Positive is a forward load.
    // Effective angle includes grade, IMU bias and external force residuals.
    float payloadTilt() const {return state.loadTilt;}
    float payloadRate() const {return state.loadRate;}
    float weakDrive() const {return state.weakDrive;}
    float assist() const {return state.assist;}
    // The pitch observer must see the request actually sent to the allocator.
    void appliedDrive(float u){state.prev=u;}
    float integralTrim() const {return state.offset;}
    float estimatedLength() const {return state.length;}
    float estimatedResponse() const {return state.response;}
    float margin() const {return state.margin;} // normalized drive reserve, signed
    bool warning() const {return state.warning;} // sustained negative margin
    float intervention() const {return state.pressure;} // 0 to 1
};
 } // namespace detail

// 200 Hz straight-ahead controller. Heading is relative to the supported start.
// Encoder yaw = (right travel - left travel) / track width, in radians.
// Positive body-Z gyro is leftward rotation, rad/s. Zero both encoders at reset.
template<Mode policy> class Controller {
    float yawPrior=.31f, crossPrior=0;
    uint16_t yawFits=0;
    static float limit(float v,float lo,float hi){return v<lo?lo:(v>hi?hi:v);}
    static float soft(float v,float band){return v-limit(v,-band,band);}
    float diffLag=0, slipRisk=0, startCap=0;
    float psi=0,rate=0,prevU=0,prevD=0,lagU=0,lagD=0;
    float sumU=0,sumD=0,sumW=0,lastU=0,lastD=0,lastW=0;
    float uu=0,dd=0,ud=0,uy=0,dy=0;
    float gain=62.f,b=0,inv=1.f/70.f;
    uint8_t block=3;
    bool ready=false,awake=false;
    // Fit the change of yaw rate to delayed, allocated drive on both sides.
    // The equivalent sum/difference basis lets us regularize each axis separately.
    void identify(float gyroZ,float innovation) {
        lagU+=.18f*(prevU-lagU);
        lagD+=.18f*(prevD-lagD);
        sumU+=lagU; sumD+=lagD; sumW+=gyroZ;
        if(++block<6)return; // offset from the heavier pitch identification tick
        block=0;
        float u=(sumU+lastU)*(1.f/12.f),d=(sumD+lastD)*(1.f/12.f);
        float a=(sumW-lastW)*(1.f/.18f);
        lastU=sumU; lastD=sumD; lastW=sumW;
        sumU=0; sumD=0; sumW=0;
        if(!ready){ready=true;lastU*=2;lastD*=2;lastW*=2;return;}
        if(!awake || fabsf(innovation)>.06f || fabsf(u)>.82f ||
           (fabsf(u)<.080f && fabsf(d)<.009f))return;
        float model=gain*(d-b*u);
        a=model+limit(a-model,-8.f,8.f);
        uu=.99f*uu+u*u; dd=.99f*dd+d*d; ud=.99f*ud+u*d;
        uy=.99f*uy+u*a; dy=.99f*dy+d*a;
        // Center the ridge prior on the profile if one was loaded.
        float C=uu+.012f,A=dd+.005f,F=ud,Y=dy+yawPrior,U=uy+crossPrior;
        ++yawFits;
        float den=A*C-F*F;
        gain=limit((C*Y-F*U)/den,30.f,240.f);
        inv=1.f/limit(gain,55.f,160.f);
        b=limit((F*Y-A*U)/den/gain,-.20f,.20f);
    }
public:
    detail::PitchCore<policy> balance;
    uint16_t yawUpdates() const {return yawFits;}
    Profile profile() const {
        return {balance.estimatedLength(),balance.estimatedResponse(),gain,b};
    }
    // Call only while disarmed. Invalid profiles must leave motors disabled.
    bool begin(const Profile& p){
        reset();
        if(!p.valid()) return false;
        balance.initialize(p);
        gain=p.yawGain;
        b=p.mismatch;
        inv=1.f/limit(gain,55.f,160.f);
        yawPrior=.005f*gain;
        crossPrior=-.012f*gain*b;
        return true;
    }
    struct Motors {float left,right,common; bool limited;};
    // Preserve the pitch request even if steering would saturate either wheel.
    static Motors allocate(float common,float turn){
        common=limit(common,-1.f,1.f);
        float room=1.f-fabsf(common);
        float d=limit(turn,-room,room);
        return {common-d,common+d,common,d!=turn};
    }
    Motors update(float pitch,float pitchRate,float speed,float position,
                  float gyroZ,float encoderYaw,float probe=0,float turnProbe=0){
        rate+=.32f*(gyroZ-rate);
        psi+=.005f*gyroZ;
        float innovation=encoderYaw-psi;
        psi+=.006f*limit(innovation,-.04f,.04f);
        if(fabsf(rate)>.026f || fabsf(psi)>.009f) awake=true;
        // A rapid change in encoder/gyro disagreement is evidence of unequal
        // slip. A steady offset is harmless and decays out of this calculation.
        float change=innovation-diffLag;
        diffLag+=.21f*change;
        float excess=soft(change,.011f);
        float target=limit(68.f*fabsf(excess),0.f,1.f);
        slipRisk=target>slipRisk ? target : .940f*slipRisk;
        {
            float error=limit(4.5f*fabsf(excess),0.f,fabsf(speed));
            if(prevU*speed>0) speed-=speed>0?error:-error;
        }
        float u=balance.update(pitch,pitchRate,speed,position);
        if(policy==Adaptive)identify(gyroZ,innovation);
        float corr=-(60.f*soft(psi,.002f)+11.f*soft(rate,.008f))*inv;
        // Identification uses the delayed signals actually allocated below.
        // A probe can only use available torque and is subject to the same grip limits.
        u=limit(u+probe,-1.f,1.f);
        float request=(awake ? b*u+limit(corr,-.17f,.17f) : 0.f)+turnProbe;
        {
            request*=1.f-slipRisk;
            float cap=1.f-.90f*slipRisk;
            // Take up clearance progressively at startup. If the body is
            // still falling, release the constraint earlier to preserve pitch.
            if(startCap<1.f){
                if(startCap==0)startCap=.20f;
                else {
                    startCap+= .045f;
                    if(startCap>.25f && pitch*pitchRate>.00045f)startCap+=.38f;
                }
                if(cap>startCap) cap=startCap;
            }
            u=limit(u,-cap,cap);
            balance.appliedDrive(u);
        }
        Motors m=allocate(u,request);
        prevU=u; prevD=.5f*(m.right-m.left);
        return m;
    }
    float slipIndicator()const{return slipRisk;}
    float heading()const{return psi;}
    float mismatch()const{return b;}
    // Effective yaw acceleration per unit wheel command, rad/s^2, positive magnitudes.
    float leftGain()const{return .5f*gain*(1.f+b);}
    float rightGain()const{return .5f*gain*(1.f-b);}
    void reset(){*this=Controller();}
};
} // namespace tw
