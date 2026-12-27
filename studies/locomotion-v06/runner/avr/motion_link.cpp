// Link-size harness only. No live I/O. In the real adapter capture packets
// atomically, independently interlock power and monitor actual deadlines.
#include <Arduino.h>
#include "../Tiltrum/src/Tiltrum.h"
tw::MotionDrive motion;
volatile uint8_t loadClass,centered,shifting,cmd;
volatile bool mapEnabled;volatile float sill;
volatile bool arm,verified,loadedOK,newSample;
volatile uint16_t emptyG,loadG;
volatile float length,frame[6],v,z,left,right;
uint32_t last;
void setup(){last=micros();}
void loop(){
    if(arm&&!motion.healthy()){
        arm=false;newSample=false;cmd=0;
        tw::LoadLimits limits{centered,shifting};
        bool ok=verified&&(!loadG||(loadedOK&&limits.allows(tw::Cargo(loadClass),emptyG,loadG,verified)));
        if(ok&&motion.begin({length})&&mapEnabled)motion.planSill(sill,verified);
        last=micros();return;
    }
    uint32_t dt=micros()-last;
    if(!verified || dt>=10000){motion.abort();left=right=0;return;}
    if(dt<5000)return;
    last+=5000;
    if(cmd==1)motion.request(v,z);
    if(cmd==2)motion.brake();
    cmd=0;
    auto o=motion.tick(frame[0],frame[1],frame[2],frame[3],frame[4],frame[5],newSample);
    newSample=false;left=o.left;right=o.right;
}
