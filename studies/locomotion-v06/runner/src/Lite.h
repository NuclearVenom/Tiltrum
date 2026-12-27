#pragma once
#include "Balance.h"
#include <string.h>
#ifdef __AVR__
#include <avr/pgmspace.h>
#endif
// Fixed-point hybrid. The 200 Hz loop uses Q13 for SI inputs and effort,
// Q6 for response, Q8 for gain and Q10 for the prediction coefficient.
// Integer state uses saturated 16-bit stores and 32-bit intermediate math.
namespace tw {
class Lite {
    typedef int32_t I;
    typedef int16_t S;
    static const I Q=8192;
    static_assert(sizeof(float)==4,"binary32 input required");
    static I absq(I x){return x<0?-x:x;}
    static I clamp(I x,I low,I high){return x<low?low:x>high?high:x;}
    static I sat(I x){return clamp(x,-32767,32767);}
    static I soft(I x,I band){return x-clamp(x,-band,band);}
    // Extract the rounded upper half in three left shifts. All narrow
    // products here have a bounded Q13 result. Wide paths retain 32 bits.
    static inline I mul(S a,S b){
        uint32_t bits=uint32_t(I(a)*b+4096);
        return S((bits<<3)>>16);
    }
    static inline I wide(I a,I b){
        I v=(a*b+4096)>>8;
#ifdef __AVR__
        asm("" : "+r"(v)); // keep the byte shift separate on avr-gcc
#endif
        return v>>5;
    }
    // Convert a bounded, finite IEEE binary32 value to nearest Q13.
    // Keep the top 16 significand bits. For |x|<4 no lower bit affects
    // rounding to the nearest integer with ties away from zero.
    static inline S code(float x){
        uint32_t bits; memcpy(&bits,&x,4);
        uint8_t exp=uint8_t(bits>>23);
        if(exp<113)return 0;
        uint16_t a=(bits>>8)|0x8000u;
        if(exp>=129)a=32767;
        else {a>>=128-exp;a=(a>>1)+(a&1u); if(a>32767)a=32767;}
        return bits>>31?-S(a):S(a);
    }
    // Table of Q13 reciprocals for denominators from 1 through 33.
    // Input is Q10. Interpolate between knots spaced by 1/8.
    static I reciprocal(uint16_t extra){
        static const uint16_t table[257]
#ifdef __AVR__
        PROGMEM
#endif
        ={
            8192,7282,6554,5958,5461,5041,4681,4369,4096,3855,3641,3449,3277,3121,2979,2849,
            2731,2621,2521,2427,2341,2260,2185,2114,2048,1986,1928,1872,1820,1771,1725,1680,
            1638,1598,1560,1524,1489,1456,1425,1394,1365,1337,1311,1285,1260,1237,1214,1192,
            1170,1150,1130,1111,1092,1074,1057,1040,1024,1008,993,978,964,950,936,923,
            910,898,886,874,862,851,840,830,819,809,799,790,780,771,762,753,
            745,736,728,720,712,705,697,690,683,676,669,662,655,649,643,636,
            630,624,618,612,607,601,596,590,585,580,575,570,565,560,555,551,
            546,542,537,533,529,524,520,516,512,508,504,500,496,493,489,485,
            482,478,475,471,468,465,462,458,455,452,449,446,443,440,437,434,
            431,428,426,423,420,417,415,412,410,407,405,402,400,397,395,392,
            390,388,386,383,381,379,377,374,372,370,368,366,364,362,360,358,
            356,354,352,350,349,347,345,343,341,340,338,336,334,333,331,329,
            328,326,324,323,321,320,318,317,315,314,312,311,309,308,306,305,
            303,302,301,299,298,297,295,294,293,291,290,289,287,286,285,284,
            282,281,280,279,278,277,275,274,273,272,271,270,269,267,266,265,
            264,263,262,261,260,259,258,257,256,255,254,253,252,251,250,249,
            248,
        };
        uint8_t i=extra>>7;
#ifdef __AVR__
        I a=pgm_read_word(table+i),b=pgm_read_word(table+i+1);
#else
        I a=table[i],b=table[i+1];
#endif
        return a+(((b-a)*(extra&127)+64)>>7);
    }
    static I mag1(I x){return clamp(x,0,Q);}
    bool ready=false,awake=false,dirty=false;
    S length=0, response=0, gain=0, damp=0, kv=0, kx=0, weak=0, c10=0;
    S inverse=0, shortage=0, weakLoad=0, weakBrake=0, kRate=0, kAngle=0, arm=0;
    I scaledAngle=0;
    S yawP=0,yawD=0,bias=0,sqrtA=0;
    S prev=0,lag=0,play=0,relative=0,load=0,oldW=0;
    S psi=0,yawV=0,slip=0,diff=0,ramp=0;
    I head=0,integral=0,sw=0,su=0,xx=4733,xy=0;
    S wo=0,vo=0,uo=0,guard=8192,slow=0,residual=0;
    S tilt1=0,tilt=0,tiltStep=0,weakDrive=0,pressure=0,margin=8192;
    I activity=0;
    uint8_t count=0,age=255,rev=0,over=0,quiet=0;
    int8_t sign=0;
    bool alarm=false;
    // Recompute only when the drive response changes. Split across samples.
    void schedule(){
        const I b=response; // 64 per rad/s^2
        weak=mag1(((18*64L-b)*2341)>>8);
        I fast=clamp(((b-3200)*328)>>8,0,Q);
        gain=mul(2909+10830848L/(b+512),Q-(fast>>2));
        damp=682+mul(784,weak);
        kv=2382+mul(42,weak);
        kx=2065-mul(898,weak);
        inverse=(Q*64+b/2)/b;
        I lb=(b*length+1024)>>11; // Q8 acceleration
        arm=clamp((lb*178)>>8,0,32767);
        shortage=mag1(((2662-lb)*1147)>>8);
        weakBrake=mag1(Q-4*lb);
        weakLoad=mag1(((3311-lb)*819)>>8);
        I hb=(b*178)>>6;
        c10=clamp((((hb*(I(damp)+89))>>10)*gain+8192)>>14,0,32767);
        kRate=clamp((I(sqrtA)*inverse+512)>>10,0,32767);
        kAngle=clamp(wide(scaledAngle,inverse),0,32767); // Q11, 13.2/(LB)
    }
    void observe(I th,I w,I v,I trim){
        lag+=mul(1638,I(prev)-lag);
        sw+=w;su+=lag;
        if(++count<6){
            if(dirty){schedule();dirty=false;}
            return;
        }
        count=0;
        I wc=(((sw+1)>>1)*10923+16384)>>15,uc=(su*10923+32768)>>16,dw=wc-wo,dv=v-vo,u=(uc+uo)>>1;
        sw=su=0;wo=wc;vo=v;uo=uc;
        I rem=dv+wide(length,dw);
        residual=clamp(mul(5571,residual)+2*(absq(rem-wide(1679,th+trim))-369),0,3932);
        I innov=clamp(rem*19/4-th-tilt1,-4063,4063);
        tilt1=clamp(tilt1+mul(324,innov),-1720,1720);
        tiltStep=mul(614,I(tilt1)-tilt);
        tilt+=tiltStep;
        weakDrive+=mul(1802,I(shortage)-weakDrive);
        // Downweighted least squares on 30 ms blocks of normal motion.
        if(absq(dw)>311 && absq(dw)<32768 && absq(dv)<11059 &&
           absq(u)>546 && dw*u<0){
            I uu=mul(u,u);
            I wt=reciprocal((9*uu)>>4);
            xx=wide(xx,7700)+4*mul(wt,uu);
            xy=clamp(wide(xy,7700)+4*wide(wt,-wide(u,dw)),0,240000L);
            response=clamp((xy*2133+xx/2)/xx,256,20480);
            dirty=true;
        }
    }
    I pitchLoop(I th,I w,I v,I x,I reference=0,I assist=0){
        I trim=(integral+4096)>>13;
        observe(th,w,v+reference,trim);
        if(age<255)++age;
        int8_t dir=(prev>2294)-(prev< -2294);
        if(dir && dir!=sign){
            rev=age<23?rev+1:0;age=0;sign=dir;
            if(rev>=3){guard=clamp(mul(6062,guard),1065,Q);rev=0;}
        }
        if(age>140 && guard<7936)guard+=((Q-guard)*27+32768)>>16;
        if(absq(th+trim)<287 && absq(v)<983 && absq(x)<1229){
            activity+=wide(w,w);
            if(++quiet==60){
                if(activity>5407 && guard>3932)guard=clamp(mul(6963,guard),3932,Q);
                quiet=0;activity=0;
            }
        }else{quiet=0;activity=0;}
        if(absq(prev)<8028 || I(prev)*x<0)
            integral=clamp(integral+((x*5290+512)>>10),-16777216L,16777216L);
        trim=(integral+4096)>>13;
        I e=th+trim,Lw=sat(wide(length,w));
        I bound=1939+mul(334,mag1((I(response)*1311)>>8));
        I track=clamp(wide(kv,v+mul(7213,Lw))+mul(kx,x),-bound,bound);
        I K=mul(gain,guard); // Q8
        I u0=e+mul(damp,w)+track+assist;
        load=clamp(I(load)+mul(700,I(lag)-load)+((wide(w-oldW,inverse)*17491+512)>>10),-12288,12288);
        oldW=w;
        relative=(I(relative)>>1)+mul(5079,lag);
        play=clamp(I(play)+relative,-Q,Q);
        if(absq(play)==Q)relative=0;
        // First-order divergent-mode forecast at an average delay of 25 ms.
        I drive=(I(kAngle)*(e+wide(369,v))>>11)+mul(3277,load);
        // Extreme Q13 input combinations can overflow the forecast product.
        // Outside this interval the final need is already saturated.
        I deltaDrive=clamp(drive-lag,-250000L,250000L);
        I need=sat(drive+wide(kRate,w)+wide((I(sqrtA)*205)>>10,deltaDrive));
        I future=v+reference+mul(arm,lag);
        I authority=clamp(7455-wide(2867,need>=0?future:-future),1720,Q);
        margin=mul(authority,Q-residual)-absq(need);
        if(margin<0){if(over<16)++over;if(over==16)alarm=true;}
        else{over=0;if(margin>1229)alarm=false;}
        I impulse=v+mul(7396,Lw)-slow;
        slow=sat(I(slow)+wide(399,impulse));
        I risk=mag1(3*(5755+mul(741,weakLoad)+wide(13948,absq(impulse))-margin));
        pressure+=mul(risk>pressure?5325:737,risk-pressure);
        I f=mul(pressure,1337+mul(3432,weakLoad));
        I corr=wide(2479,e)-mul(124,w)-wide(1195,impulse)+mul(495,x);
        u0+=mul(f,corr);
        I delta=I(tilt)-trim;
        I offset=mul(1310+mul(550,weakDrive),delta)+mul(5463,clamp(tiltStep,-111,111));
        if(!count)integral=clamp(integral+85*delta,-16777216L,16777216L);
        I relax=mul(weakDrive,3291+mul(4901,pressure));
        u0+=clamp(offset+mul(relax,wide(453,e)-wide(122,v+Lw)+mul(17,w)-mul(131,x)),-1311,1311);
        I demand=clamp(((K*sat(u0)+128)>>8)+mul(f,mul(4689,load)-mul(2147,need)),-65535,65535);
        I C=mul(c10,guard);
        I ceiling=clamp(7946-wide(2863,future),1966,Q);
        I floor=-clamp(7946+wide(2863,future),1966,Q);
        I lead=demand+((K*wide(178,w-mul(5704,v)+wide(13107,e)))>>8)+((C*(I(load)-lag))>>10);
        I direction=lead>=0?1:-1;
        I gap=(Q-direction*clamp(I(play)+relative,-Q,Q))>>1;
        I approach=mag1(direction*relative);
        I blend=mul(C,6597-mul(974,gap));
        I wp=sat(w+wide((I(response)*178)>>6,I(load)-lag));
        I reserve=clamp(wp>0?ceiling-load:load-floor,1966,11469);
        I stop=0;
        if(absq(wp)>160){
            I halfInverse=reciprocal((reserve-1966)>>1);
            // 1966 is about .24, hence .5/.24 = 2.083.
            stop=clamp(wide(wide(wp,wp),mul(inverse,halfInverse))*533>>8,0,1229);
        }
        I adj=mul(4297,wp>0?stop:-stop)+mul(weakBrake,mul(767,load)+mul(822,track));
        I corrected=clamp(lead+((K*adj)>>8),-262144L,262144L);
        I forecast=lag+wide(clamp(corrected-lag,-250000L,250000L),reciprocal(blend));
        I weight=6411+mul(1781,mag1(2*(absq(forecast)-4050)));
        I u=demand+wide(weight,clamp(forecast-demand,-131071,131071));
        I take=clamp(wide(absq(lead),335),0,2048);
        u+=direction*(mul(gap,take)-mul(2065,approach));
        return clamp(u+wide(6875,clamp(u,floor,ceiling)-u),-Q,Q);
    }
public:
    struct Pair {int16_t left,right,common;bool limited;};
    struct Motors {float left,right,common;bool limited;};
    bool begin(const Profile& p){
        *this=Lite();
        if(!p.valid())return false;
        length=code(p.length);
        response=I(64*p.response+.5f);
        scaledAngle=I(27033.6f/p.length+.5f);
        sqrtA=I(sqrtf(22.f/p.length)*1024+.5f);
        bias=code(p.mismatch);
        float y=p.yawGain<55?55:p.yawGain>160?160:p.yawGain;
        yawP=code(60.f/y);yawD=code(11.f/y);
        xy=(xx*response+1066)/2133;
        schedule();
        ready=true;return true;
    }
    Pair step(S pitch,S pitchRate,S speed,S distance,S gyroZ,S encYaw){
        return follow(pitch,pitchRate,speed,distance,gyroZ,encYaw,0,0,Q);
    }
    // The motion supervisor subtracts its accumulated references before
    // quantization. Keep actual speed for identification and headroom.
    Pair follow(S pitch,S pitchRate,S speed,S distance,S gyroZ,S encYaw,S vRef,S steerFF,S steerScale,S assist=0){
        if(!ready)return {0,0,0,false};
        I v=speed;
        yawV+=wide(2621,I(gyroZ)-yawV);
        head=clamp(head+((I(gyroZ)*328+128)>>8),-8388352,8388352);
        psi=head>>8;
        I innov=I(encYaw)-psi;
        head=clamp(head+((clamp(innov,-328,328)*393)>>8),-8388352,8388352);
        psi=head>>8;
        if(absq(yawV)>213 || absq(psi)>74)awake=true;
        I change=innov-diff;
        diff=sat(I(diff)+wide(1720,change));
        I excess=absq(soft(change,90));
        I risk=mag1(excess*68);
        slip=risk>slip?risk:mul(7700,slip);
        if(I(prev)*v>0)v=soft(v,(excess*9)>>1);
        I u=pitchLoop(pitch,pitchRate,v,distance,vRef,assist);
        I damping=wide(yawP,soft(psi,16))+mul(yawD,soft(yawV,66));
        I correction=wide(steerScale,clamp(damping,-3200,3200));
        I turn=(awake||steerFF)?mul(Q-slip,mul(bias,u)+clamp(I(steerFF)-correction,-1393,1393)):0;
        I cap=Q-mul(7373,slip);
        if(ramp<Q){
            if(ramp==0)ramp=1638;
            else{ramp+=369;if(ramp>2048 && I(pitch)*pitchRate>30199)ramp+=3113;}
            if(cap>ramp)cap=ramp;
        }
        u=prev=clamp(u,-cap,cap);
        I room=Q-absq(u),d=clamp(turn,-room,room);
        return {S(u-d),S(u+d),S(u),turn!=d};
    }
    static S quantize(float f){return code(f);}
    S slipQ()const{return slip;}
    // Inferred dynamic tilt minus the slow integral's equilibrium trim, Q13.
    S untrimmedTiltQ() const {return S(I(tilt1)-((integral+4096)>>13));}
    S marginQ()const{return margin;}
    S responseQ()const{return response;}
    Motors update(float th,float w,float v,float x,float z,float yaw){
        Pair p=step(code(th),code(w),code(v),code(x),code(z),code(yaw));
        return {p.left/8192.f,p.right/8192.f,p.common/8192.f,p.limited};
    }
    bool warning() const{return alarm;}
    float driveMargin() const{return margin/8192.f;}
    float driveResponse() const{return response/64.f;}
};
}
