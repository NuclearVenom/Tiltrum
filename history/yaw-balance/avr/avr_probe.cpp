// Emulator I/O only. Do not flash this probe onto hardware.
#include "../src/TwoWheelYaw.h"
TwoWheelYaw controller;
volatile float observations[6];
volatile float left, right, mismatch, reserve, intervention;
volatile uint8_t alarm;
int main(){
    while(true) {
        asm volatile("break" ::: "memory");
        auto m=controller.update(observations[0],observations[1],observations[2],observations[3],
                                 observations[4],observations[5]);
        left=m.left; right=m.right; mismatch=controller.mismatch();
        reserve=controller.balance.margin();
        intervention=controller.balance.intervention();
        alarm=controller.balance.warning();
    }
}
