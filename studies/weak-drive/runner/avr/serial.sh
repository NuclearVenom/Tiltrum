#!/bin/bash
set -euo pipefail
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
avr-objcopy -O binary -R .eeprom build/uno/exampleCommission.elf build/uno/serial.bin
build/traces "$dir" >/dev/null
node avr/serial.cjs "$dir/commission1_3.raw" |tee results/serial.txt
