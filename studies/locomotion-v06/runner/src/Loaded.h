#pragma once
#include "Measure.h"
namespace tw {
// Coordinates relative to the axle when upright. Forward is positive.
// The body term is unloaded first moment / total empty mass (including wheels).
struct Center {
    float forward=0,up=0,body=0;
    bool valid() const {
        return up>=.020f && up<=1.40f && body>=.035f && body<=.70f && fabsf(forward)<.22f;
    }
};
namespace moment {
#ifdef __AVR__
#define TW_FLASH PROGMEM
inline float readWeight(const float* a){return pgm_read_float(a);}
#else
#define TW_FLASH
inline float readWeight(const float* a){return *a;}
#endif
#include "MomentModel.inc"
#undef TW_FLASH
inline void layer(const float* p,const float* x,float* y,uint8_t n,uint8_t m){
    for(uint8_t j=0;j<m;j++){
        float a=0;
        for(uint8_t k=0;k<n;k++)a+=x[k]*readWeight(p++);
        a+=readWeight(p++);
        y[j]=a>0?a:0;
    }
}
// Run once with motors DISARMED. Never call from a control ISR.
inline Center estimate(const Motion& empty,const Motion& loaded,const Readings& d){
    float a[22],b[24];
    d.features(empty,loaded,a);
    for(uint8_t i=0;i<22;i++){
        float f=(a[i]-readWeight(mean+i))*readWeight(inv+i);
        a[i]=f>5?5:(f< -5?-5:f);
    }
    layer(dense0,a,b,22,24);
    layer(dense1,b,a,24,12);
    layer(dense2,a,b,12,2);
    Center c;
    c.up=d.length*b[0];c.body=d.length*b[1];
    // Small-angle equilibrium on the same level floor. Subtract the empty
    // reference to suppress IMU zero error and controller trim.
    c.forward=(empty.tail-loaded.tail)*(c.body/d.q+c.up);
    return c;
}
}
class LoadedCheck {
public:
    enum Stage:uint8_t {Idle,WaitEmptyFront,EmptyFront,WaitEmptyBack,EmptyBack,
        WaitLoadedFront,LoadedFront,WaitLoadedBack,LoadedBack,Disarm,Passed,Failed};
    enum Reason:uint8_t {None,Order,Conditions,ProfileError,Mass,Sensor,ReleaseAngle,Limit,
        Baseline,Settling,Inconsistent,ModelRange,Lever,Offset,Cancelled};
    struct Output {float left,right;};
private:
    Stage state=Idle;
    Reason reason=None;
    Length length{};
    Readings input{};
    Motion empty,loaded;
    SingleDrive drive;
    Window window;
    float firstMean=0;
    uint16_t ticks=0,heavy=0;
    bool warned=false;
    Cargo kind=Cargo::Unknown;
    bool stop(Reason r){if(state!=Failed)reason=r;state=Failed;return false;}
    bool reference()const{return state==EmptyFront||state==EmptyBack;}
    int8_t sign()const{return state==EmptyFront||state==LoadedFront?1:-1;}
    bool acceptableWindow() const{
        const Window& w=window;
        return !warned && w.lastX<200*.090f*.090f && w.lastV<200*.057f*.057f &&
           w.lastW<200*.12f*.12f && w.variance-w.mean*w.mean*.005f<200*.012f*.012f &&
           fabsf(w.prevMean-w.mean)<200*.012f && w.limited<=40;
    }
public:
    Stage stage()const{return state;}
    Reason failure()const{return reason;}
    bool running()const{return reference()||state==LoadedFront||state==LoadedBack;}
    void abort(){stop(Cancelled);}
    bool begin(Length p,LoadLimits caps,Cargo cargo,uint32_t emptyG,uint32_t loadG,uint16_t radiusMM,bool conditionsVerified){
        if(state!=Idle)return stop(Order);
        if(!conditionsVerified)return stop(Conditions);
        if(!p.valid()||!caps.valid()||radiusMM<32||radiusMM>115)return stop(ProfileError);
        if(!caps.allows(cargo,emptyG,loadG,true)||100UL*loadG<15UL*emptyG)return stop(Mass);
        input=Readings{p.metres,float(loadG)/emptyG,.001f*radiusMM};
        length=p;kind=cargo;state=WaitEmptyFront;
        return true;
    }
    bool arm(Stage next,bool verified){
        if(!verified)return stop(Conditions);
        if(!((state==WaitEmptyFront&&next==EmptyFront)||(state==WaitEmptyBack&&next==EmptyBack)||
             (state==WaitLoadedFront&&next==LoadedFront)||(state==WaitLoadedBack&&next==LoadedBack)))return stop(Order);
        if(!drive.begin(length))return stop(ProfileError);
        window=Window{};ticks=0;warned=false;
        state=next;return true;
    }
    // Adapter checks 5 ms timing, sensor freshness, conditions and interlocks.
    // Zero commands on the final sample of each phase and on every fault.
    Output tick(float t,float w,float v,float x,float z,float yaw,bool healthy){
        if(!healthy){stop(Sensor);return {};}
        if(!running()){stop(Order);return {};}
        if(!(fabsf(t)<.215f && fabsf(w)<5 && fabsf(v)<1.8f && fabsf(x)<.40f &&
             fabsf(z)<10 && fabsf(yaw)<3)){stop(Limit);return {};}
        if(!ticks && !(t*sign()>.048f&&t*sign()<.074f)){stop(ReleaseAngle);return {};}
        auto u=drive.update(t,w,v,x,z,yaw);
        uint16_t end=reference()?1200:2000;
        window.sample(reference()?empty:loaded,sign(),ticks,t,w,v,x,u.common,end);
        if(ticks>=end-200 && drive.warning())warned=true;
        if(++ticks<end)return {u.left,u.right};
        if(reference()){
            if(warned||window.variance>=200*.035f*.035f||window.lastW>=200*.12f*.12f||
               window.lastV>=200*.08f*.08f||window.lastX>=200*.10f*.10f)stop(Baseline);
        }else{
            if(window.limited>heavy)heavy=window.limited;
            if(!acceptableWindow())stop(Settling);
            else if(state==LoadedFront)firstMean=window.mean;
            else if(fabsf(firstMean-window.mean)>200*.012f)stop(Inconsistent);
        }
        if(state!=Failed)state=Stage(uint8_t(state)+1);
        return {};
    }
    // A nonzero result with a rejected lever or offset is diagnostic only.
    // Always use the boolean decision plus independent protection.
    bool finish(Center& c,bool disarmed,bool verified){
        c=Center{};
        if(!disarmed||!verified)return stop(Conditions);
        if(state!=Disarm)return stop(Order);
        c=moment::estimate(empty,loaded,input);
        if(!c.valid()){c=Center{};return stop(ModelRange);}
        const float delta=fabsf(empty.tail-loaded.tail);
        if(delta>(kind==Cargo::Centered?.014f:.100f))return stop(Offset);
        if(input.q*c.up>(heavy>=4?.90f:1.20f)*c.body)return stop(Lever);
        state=Passed;return true;
    }
};
}
