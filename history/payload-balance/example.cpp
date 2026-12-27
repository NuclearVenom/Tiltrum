// Integration example. This adapter contains no hardware I/O.
// Call after a supported start with the encoder origins set to zero.
// Do not arm motors without an independent fall cutoff, watchdog and current limit.
#include "src/TwoWheelLoad.h"

struct TwoWheelAdapter {
    TwoWheelLoad control;
    float origin=0;
    float speedHistory[6]={};
    unsigned slot=0;

    void reset(float pitchRad){
        control.reset();
        origin=pitchRad;
        for(unsigned i=0;i<6;++i) speedHistory[i]=0;
        slot=0;
    }

    // Call at 200 Hz. Pass a fused pitch estimate and calibrated body rates.
    // Use unwrapped shaft angles referenced to the body, adjusted for gear ratio.
    // Wheel-positive is forward on BOTH sides. Positive pitch is a forward lean.
    // Positive yaw is counterclockwise viewed from above. Dimensions in meters.
    TwoWheelLoad::Motors tick(float pitchRad,float gyroY,float gyroZ,
                             float leftRad,float rightRad,float radius,float track){
        float distance=radius*(.5f*(rightRad+leftRad)+pitchRad-origin);
        float speed=(distance-speedHistory[slot])*(1.f/.030f);
        speedHistory[slot]=distance;
        if(++slot==6)slot=0;
        float encYaw=radius*(rightRad-leftRad)/track;
        return control.update(pitchRad,gyroY,speed,distance,gyroZ,encYaw);
    }
};
// The returned left/right values request normalized torque in [-1,1].
// Apply each through its own calibrated motor driver. Monitor control.balance.warning().
// Refuse invalid sensor data or dimensions in the hardware layer before calling tick.
