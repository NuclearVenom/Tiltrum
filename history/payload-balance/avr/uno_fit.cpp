// Link and size test only. No hardware access to sensors or motors.
#include <Arduino.h>
#include "../example.cpp"

TwoWheelAdapter robot;
volatile float inputs[5];
volatile float outputs[2];
uint32_t previous;

void setup() {
    robot.reset(inputs[0]);
    previous=micros();
}

void loop() {
    if (uint32_t(micros()-previous)<5000UL) return;
    previous+=5000;
    auto motors=robot.tick(inputs[0],inputs[1],inputs[2],inputs[3],inputs[4],.055f,.18f);
    outputs[0]=motors.left;
    outputs[1]=motors.right;
}
