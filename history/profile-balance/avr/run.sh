#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p ../build/avr
for name in "$@"; do
 case "$name" in
   cal) mode=4;; fixed) mode=1;; hybrid) mode=2;; adaptive) mode=3;; *)exit 1;;
 esac
 p=../build/avr/$name
 avr-g++ -Os -Wall -Wextra -std=gnu++11 -mmcu=atmega328p -DMODE=$mode -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections probe.cpp -o "$p.elf"
 avr-size "$p.elf" |tee ../results/probe_$name.txt
 avr-objcopy -O binary -R .eeprom "$p.elf" "$p.bin"
 avr-nm -S "$p.elf" > "$p.sym"
 node probe.cjs "$name" traces/"$name"_*.gz
done
