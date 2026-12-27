// Link-only application harness. Supply real sensors, interlock and a motor
// driver in the application. This sketch has no motor pins and cannot arm one.
#include <Arduino.h>
#include "choose.h"
Unit robot;
volatile float inputs[5],outputs[2];
volatile bool armed;
float ring[6],origin;
uint8_t slot;
uint32_t last;
#if MODE==9 || MODE==4
volatile uint8_t saved[sizeof(Payload)];
#elif MODE==10
const Payload profile={.275f};
#elif MODE==6
const Payload profile={.275f,39.5f,82.5f,-.07f};
#endif
void setup(){
    origin=inputs[0];
#if MODE==6 || MODE==10
    armed=robot.begin(profile);
#else
    armed=true;
#endif
    last=micros();
}
void loop(){
    if(!armed || uint32_t(micros()-last)<5000UL)return;
    last+=5000;
    const float radius=.055f,track=.18f;
    float pitch=inputs[0],l=inputs[3],r=inputs[4];
    float d=radius*(.5f*(l+r)+pitch-origin);
    float speed=(d-ring[slot])*(1.f/.03f);
    ring[slot]=d;if(++slot==6)slot=0;
    auto m=robot.update(pitch,inputs[1],speed,d,inputs[2],radius*(r-l)/track);
    outputs[0]=m.left;outputs[1]=m.right;
#if MODE==9 || MODE==4
    if(robot.ticks==2000){
        armed=false; Payload p={};
        bool ok=robot.finish(p)==Unit::Ready;
        for(uint8_t i=0;i<sizeof p;++i)saved[i]=ok?reinterpret_cast<uint8_t*>(&p)[i]:0;
    }
#endif
}
