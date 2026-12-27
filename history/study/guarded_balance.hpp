#pragma once
#include <stdint.h>

// Simulation prototype only. Default construction uses the revised gains.
// Pass the radius in meters to enable gain scheduling.
// Call once per 5 ms with processed measurements. Positive angle leans forward.
// Output is signed fraction of maximum forward motor torque, not raw PWM.
// Construct a fresh object to reset.
struct GuardedBalance {
    float kp, kd, kv, kx, ki;
    float integral=0.f, scale=1.f, previous=0.f;
    uint8_t age=255, reversals=0;
    int8_t direction=0;
    static float clip(float a, float lo, float hi) {
        return a<lo ? lo : (a>hi ? hi : a);
    }
    GuardedBalance() : GuardedBalance(.070f) {} // upper endpoint, no radius input
    explicit GuardedBalance(float radius_m) {
        // Interpolate two sets of training gains using a geometry measurement
        // already needed for encoder odometry. Set once, before starting.
        const float u=clip((radius_m-.038f)/.032f,0.f,1.f);
        kp=6.110961f+u*(16.727549f-6.110961f);
        kd=.878519f+u*(3.501491f-.878519f);
        kv=1.381145f+u*(3.753135f-1.381145f);
        kx=1.252885f+u*(2.804320f-1.252885f);
        ki=.578667f+u*(1.304915f-.578667f);
    }
    float update(float angle_rad, float gyro_rad_s, float speed_m_s, float displacement_m) {
        const float bound=.25f*kp/ki;
        if ((previous<.98f && previous>-.98f) || displacement_m*previous<0.f)
            integral=clip(integral+.005f*displacement_m,-bound,bound);
        if(age<255) ++age;
        const int sign=(previous>.28f)-(previous<-.28f);
        if (sign && sign!=direction) {
            reversals=(age<=22 ? reversals+1 : 0);
            direction=sign; age=0;
            if(reversals>=3) {
                scale=clip(.74f*scale,.15f,1.f);
                reversals=0;
            }
        }
        if(age>140) scale+=(.005f/14.f)*(1.f-scale);
        previous=scale*(kp*angle_rad+kd*gyro_rad_s+kv*speed_m_s+kx*displacement_m+ki*integral);
        return clip(previous,-1.f,1.f);
    }
};
