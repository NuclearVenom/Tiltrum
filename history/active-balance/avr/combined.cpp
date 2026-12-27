// Instruction-emulator test. Never flash this probe to real hardware.
#include "../src/Commission.h"
volatile float input[6],output[2];
volatile uint8_t status;
tw::Profile payload;
tw::Commission robot;
int main(){
    asm volatile("break" ::: "memory");
    status=0;
    for(uint16_t i=0;;++i){
        asm volatile("break" ::: "memory");
        if(i==0)robot.arm(tw::Commission::Fit);
        if(i==2000)robot.arm(tw::Commission::Front);
        if(i==3200)robot.arm(tw::Commission::Back);
        auto m=robot.tick(input[0],input[1],input[2],input[3],input[4],input[5],true);
        output[0]=m.left;output[1]=m.right;
        if(!robot.running())status=robot.publish(payload)?0:1;
    }
}
