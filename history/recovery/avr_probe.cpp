// Emulator I/O only. Never flash this probe onto a robot.
#include "TwoWheelRecovery.h"
TwoWheelRecovery controller;
volatile float observations[4];
volatile float command, reserve, intervention;
volatile uint8_t alarm;
int main(){
    while(true) {
        asm volatile("break" ::: "memory");
        command=controller.update(observations[0],observations[1],observations[2],observations[3]);
        reserve=controller.margin();
        intervention=controller.intervention();
        alarm=controller.warning();
    }
}
