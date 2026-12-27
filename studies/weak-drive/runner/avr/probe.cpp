// Instruction emulator only. BREAK is never for physical hardware.
#include "choose.h"
volatile float input[6],output[2];
volatile uint8_t status;
Payload payload;
Unit robot;
int main(){
    asm volatile("break" ::: "memory");
#if MODE==6 || MODE==10
    status=robot.begin(payload)?0:1;
#else
    status=0;
#endif
    for(uint16_t i=0;;++i){
        asm volatile("break" ::: "memory");
#if MODE==14 || MODE==15
        if(i==0)robot.arm(Unit::Fit);
        if(i==2000)robot.arm(Unit::Front);
        if(i==3200)robot.arm(Unit::Back);
        auto m=robot.tick(input[0],input[1],input[2],input[3],input[4],input[5],true);
        if(!robot.running())status=robot.publish(payload)?0:1;
#else
        auto m=robot.update(input[0],input[1],input[2],input[3],input[4],input[5]);
#if MODE==4 || MODE==9
        if(robot.ticks==2000)status=robot.finish(payload);
#endif
#endif
        output[0]=m.left;output[1]=m.right;
    }
}
