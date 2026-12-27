// Link test of a gated deployment on an ATmega328P. No actual motor pins.
#include <Arduino.h>
#include "../src/Capacity.h"
tw::SingleDrive drive;
volatile uint8_t request;
volatile bool admitted,verified;
volatile uint16_t emptyG,loadG;
volatile float sensors[6],left,right;
volatile uint8_t centered,shifting;
volatile float length;
uint32_t last;
void setup(){last=micros();}
void loop(){
    if(!admitted && request){
        tw::Cargo kind=tw::Cargo(request);
        tw::LoadLimits limits{centered,shifting};
        request=0;
        admitted=limits.allows(kind,emptyG,loadG,verified)&&drive.begin({length});
        last=micros();return;
    }
    uint32_t dt=micros()-last;
    if(dt<5000)return;
    last+=5000;
    if(!admitted||!verified||dt>=10000){
        admitted=false;left=right=0;return;
    }
    for(uint8_t j=0;j<6;j++)if(!isfinite(sensors[j])){admitted=false;left=right=0;return;}
    auto m=drive.update(sensors[0],sensors[1],sensors[2],sensors[3],sensors[4],sensors[5]);
    left=m.left;right=m.right;
}
