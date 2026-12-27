#!/bin/bash
set -euo pipefail
mkdir -p build/avr
if [[ ! -f build/replay0.raw ]];then for f in tests/replays/*.raw.gz;do gzip -dc "$f" >"build/$(basename "$f" .gz)";done;fi
p=build/avr/loaded
avr-g++ -Os -flto -std=gnu++11 -mmcu=atmega328p -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections avr/loaded_probe.cpp -o "$p".elf
avr-objcopy -O binary -R .eeprom "$p".elf "$p".bin
avr-nm -S "$p".elf >"$p".sym
gzip -kf build/replay*.raw
(cd avr && node probe.cjs loaded ../build/replay*.raw.gz)
avr-objcopy -O binary -R .eeprom build/uno/exampleLoaded.elf build/uno/serial.bin
node avr/serial.cjs |tee results/serial.txt
