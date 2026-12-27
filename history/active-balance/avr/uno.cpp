// Arduino AVR Boards compile and size check. No motors or physical sensors.
#include <Arduino.h>
#include "../RobotProfile.h"
#include "../src/Calibrate.h"
#include "../src/Lite.h"
#if MODE==4
tw::Calibration robot;
#elif MODE==6
tw::Lite robot;
#else
tw::Controller<static_cast<tw::Mode>(MODE)> robot;
#endif
// Fused pitch and body rates, then left and right encoder angles.
volatile float inputs[5],outputs[2];
volatile bool armed;
float ring[6],origin;
uint8_t slot;
uint32_t last;
#if MODE==4
tw::Profile learned;
volatile uint8_t profileBytes[16];
#endif
void setup(){
    origin=inputs[0];
#if MODE==4
    armed=true;
#else
    armed=robot.begin(robotProfile);
#if MODE==3
    robot.balance.suppressChatter(true);
#endif
#endif
    last=micros();
}
void loop(){
    if(!armed || uint32_t(micros()-last)<5000UL)return;
    last+=5000UL;
    // Stand-in geometry and volatile inputs to include conversion in size.
    const float radius=.055f,track=.18f;
    float pitch=inputs[0],l=inputs[3],r=inputs[4];
    float d=radius*(.5f*(l+r)+pitch-origin);
    float speed=(d-ring[slot])*(1.f/.03f);
    ring[slot]=d;if(++slot==6)slot=0;
    auto m=robot.update(pitch,inputs[1],speed,d,inputs[2],radius*(r-l)/track);
    outputs[0]=m.left;outputs[1]=m.right;
#if MODE==4
    if(robot.ticks==2000){
        armed=false;
        const auto ok=robot.finish(learned)==tw::Calibration::Ready;
        for(uint8_t i=0;i<16;i++)profileBytes[i]=ok?reinterpret_cast<uint8_t*>(&learned)[i]:0;
    }
#endif
}
