// ATmega328P emulator harness. BREAK is the emulator I/O boundary.
// This executable has no pin drivers. Do not flash it on a robot.
#include "TwoWheelPredictive.h"
#ifdef SATURATION_ONLY
TwoWheelSaturationOnly controller;
#else
TwoWheelPredictive controller;
#endif
volatile float observations[4];
volatile float command;
int main(){
    while(true) {
        asm volatile("break" ::: "memory");
        command=controller.update(observations[0],observations[1],observations[2],observations[3]);
    }
}
