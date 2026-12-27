// Arduino link test. Fused sensor inputs, release switch and interlock are
// placeholders. Do not connect to a motor driver.
#include <Arduino.h>
#include "choose.h"
Unit session;
volatile float sensors[6],output[2];
volatile uint8_t request,bytes[sizeof(Payload)];
volatile bool healthy;
uint32_t last;
void setup(){last=micros();}
void loop(){
    if(!healthy){session.abort();output[0]=output[1]=0;return;}
    if(request){session.arm(Unit::Stage(request));request=0;last=micros();}
    uint32_t elapsed=micros()-last;
    if(!session.running() || elapsed<5000)return;
    last+=5000;
    auto m=session.tick(sensors[0],sensors[1],sensors[2],sensors[3],sensors[4],sensors[5],elapsed<10000);
    output[0]=m.left;output[1]=m.right;
    if(!session.running()){
        Payload p={};
        bool ok=session.publish(p);
        for(int i=0;i<sizeof p;++i)bytes[i]=ok?reinterpret_cast<const uint8_t*>(&p)[i]:0;
    }
}
