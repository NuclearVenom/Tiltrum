#include "../src/Motion.h"
tw::MotionDrive robot;
volatile float payload;
volatile float edge;
volatile float input[9],output[2];
volatile uint8_t status;
int main(){
    asm volatile("break" ::: "memory");
    status=!robot.begin({payload});
    if(edge>0)status=!robot.planSill(edge,true);
    for(;;){
        asm volatile("break" ::: "memory");
        if(input[8]>0)robot.brake();else robot.request(input[6],input[7]);
        auto pair=robot.tick(input[0],input[1],input[2],input[3],input[4],input[5],true);
        output[0]=pair.left;output[1]=pair.right;
        status=robot.status();
    }
}
