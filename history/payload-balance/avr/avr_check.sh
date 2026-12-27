#!/bin/sh
set -eu
cd "$(dirname "$0")"
trace_prefix=replay
opts=
if [ "${1:-}" = "traction" ]; then
  trace_prefix=traction
  opts=-DUSE_TRACTION
fi
avr-g++ $opts -std=gnu++11 -Os -mmcu=atmega328p -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections avr_probe.cpp -o probe.elf
avr-size probe.elf
avr-objcopy -O binary -R .eeprom probe.elf probe.bin
avr-nm -S probe.elf >probe.sym
node avr_check.cjs results/"${trace_prefix}"_*.csv
