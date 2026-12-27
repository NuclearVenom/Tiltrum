// Emulator I/O only. Do not flash this probe onto hardware.
#ifdef USE_TRACTION
#include "../src/TwoWheelLoad.h"
TwoWheelLoad controller;
#else
#include "../src/TwoWheelPayload.h"
TwoWheelPayload controller;
#endif
volatile float observations[6];
volatile float left, right, mismatch, offsetAngle, offsetRate, weakness, assist, reserve, intervention;
volatile uint8_t alarm;
int main(){
    while(true) {
        asm volatile("break" ::: "memory");
        auto m=controller.update(observations[0],observations[1],observations[2],observations[3],
                                 observations[4],observations[5]);
        left=m.left; right=m.right; mismatch=controller.mismatch();
        offsetAngle=controller.balance.payloadTilt(); offsetRate=controller.balance.payloadRate();
        weakness=controller.balance.weakDrive(); assist=controller.balance.assist();
        reserve=controller.balance.margin();
        intervention=controller.balance.intervention();
        alarm=controller.balance.warning();
    }
}
