#pragma once
#include "identify.hpp"
struct Predictive: Adaptive {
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
        Adaptive::update(th,w,v,x);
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
};
