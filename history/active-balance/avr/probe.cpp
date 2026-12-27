// Only for the instruction emulator, never flash a BREAK probe on a robot.
#include "../src/Calibrate.h"
#include "../src/Lite.h"
#if MODE==9
volatile int16_t input[6],output[2];
#else
volatile float input[6],output[2];
#endif
volatile uint8_t status;
tw::Profile payload;
#if MODE==4
tw::Calibration robot;
#elif MODE==6 || MODE==9
tw::Lite robot;
#else
tw::Controller<static_cast<tw::Mode>(MODE)> robot;
#endif
int main(){
    asm volatile("break" ::: "memory");
#if MODE!=4
    status=robot.begin(payload)?0:1;
#if MODE==3
    robot.balance.suppressChatter(true);
#endif
#else
    status=0;
#endif
    for(;;){
        asm volatile("break" ::: "memory");
#if MODE==9
        auto m=robot.step(input[0],input[1],input[2],input[3],input[4],input[5]);
#else
        auto m=robot.update(input[0],input[1],input[2],input[3],input[4],input[5]);
#endif
        output[0]=m.left;output[1]=m.right;
#if MODE==4
        if(robot.ticks==2000)status=robot.finish(payload);
#endif
    }
}
