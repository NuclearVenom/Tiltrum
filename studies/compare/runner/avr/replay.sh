#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
mkdir -p results build/avr
g++ -std=c++17 -O3 -ffp-contract=off avr/traces.cpp -o build/traces
build/traces "$dir" | tee results/replay-designs.csv
gzip -1 "$dir"/*.raw
cd avr
while read -r name mode; do
    prefix="../build/avr/$name"
    opts=(-O2)
    if [[ $mode -ge 14 ]];then opts=(-Os -flto -fno-inline -fno-ipa-cp -mcall-prologues -mrelax); fi
    avr-g++ "${opts[@]}" -Wall -Wextra -std=gnu++11 -mmcu=atmega328p -DF_CPU=16000000UL \
      -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections -DMODE="$mode" probe.cpp -o "$prefix.elf"
    avr-objcopy -O binary -R .eeprom "$prefix.elf" "$prefix.bin"
    avr-nm -S "$prefix.elf" > "$prefix.sym"
done <modes
bad=0
for name in commission1 commission4 onefit fourfit rls single four pid lqr; do
    node probe.cjs "$name" "$dir/$name"_*.raw.gz || bad=1
done
exit $bad
