// ATmega328P emulator harness. BREAK is the emulator I/O boundary.
// This executable has no pin drivers. Do not flash it on a robot.
#include "identify.hpp"
Adaptive controller;
volatile float observations[4];
volatile float command;
int main(){
    while(true) {
        asm volatile("break" ::: "memory");
        command=controller.update(observations[0],observations[1],observations[2],observations[3]);
    }
}
