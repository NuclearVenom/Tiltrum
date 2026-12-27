#!/bin/bash
set -euo pipefail
mkdir -p build/avr results
g++ -std=c++17 -ffp-contract=off -fopenmp -O3 tests/verify.cpp -o build/verify
build/verify |tee results/verification.txt
avr-g++ -Os -flto -std=gnu++11 -mmcu=atmega328p -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections avr/cap_probe.cpp -o build/avr/capacity.elf
avr-objcopy -O binary -R .eeprom build/avr/capacity.elf build/avr/capacity.bin
avr-nm -S build/avr/capacity.elf >build/avr/capacity.sym
gzip -kf build/cap_*.raw
(cd avr && node probe.cjs capacity ../build/cap_*.raw.gz)
