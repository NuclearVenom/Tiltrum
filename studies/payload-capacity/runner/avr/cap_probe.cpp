#include "../src/Capacity.h"
volatile float input[6],output[2];
volatile uint8_t status;
struct Record{tw::Length value;tw::LoadLimits caps;}payload;
tw::CapacityCheck robot;
int main(){
    asm volatile("break" ::: "memory");
    status=!robot.begin(payload.value);
    for(uint16_t i=0;;++i){
        asm volatile("break" ::: "memory");
        if(i==0)robot.arm(robot.Front);
        if(i==1200)robot.arm(robot.Back);
        auto m=robot.tick(input[0],input[1],input[2],input[3],input[4],input[5],true);
        if(i==2399)status=!robot.publish(payload.value,payload.caps);
        output[0]=m.left;output[1]=m.right;
    }
}
