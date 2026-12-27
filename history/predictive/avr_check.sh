#!/bin/sh
set -eu
trace_prefix=replay
flags=""
if [ "${1:-}" = "sat" ]; then
  flags="-DSATURATION_ONLY"
  trace_prefix=satplay
fi
avr-g++ $flags -std=gnu++11 -Os -mmcu=atmega328p -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections avr_probe.cpp -o probe.elf
avr-size probe.elf
avr-objcopy -O binary -R .eeprom probe.elf probe.bin
avr-nm -S probe.elf >probe.sym
node avr_check.cjs results/"${trace_prefix}"_*.csv
