#!/bin/bash
set -euo pipefail
mkdir -p build/avr
for f in tests/replays/*.raw.gz;do gzip -dc "$f" >"build/$(basename "$f" .gz)";done
p=build/avr/motion
avr-g++ -Os -flto -std=gnu++11 -mmcu=atmega328p -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections avr/motion_probe.cpp -o "$p".elf
avr-objcopy -O binary -R .eeprom "$p".elf "$p".bin
avr-nm -S "$p".elf >"$p".sym
avr-size "$p".elf |tee results/probe.txt
(cd avr && node probe.cjs motion ../tests/replays/*.raw.gz)
avr-objcopy -O binary -R .eeprom build/uno/exampleMotion.elf build/uno/serial.bin
node avr/serial.cjs |tee results/serial.txt
