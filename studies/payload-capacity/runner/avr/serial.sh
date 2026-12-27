#!/bin/bash
set -euo pipefail
avr-objcopy -O binary -R .eeprom build/uno/exampleCapacity.elf build/uno/serial.bin
node avr/serial.cjs |tee results/serial.txt
