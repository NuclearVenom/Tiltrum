#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p ../build/avr
for name in "$@"; do
 case "$name" in
   commission) mode=10;; cal) mode=4;; lite|compact) mode=6;; native) mode=9;; adaptive) mode=3;; *)exit 1;;
 esac
 p=../build/avr/$name
 opt=-Os; if [[ "$name" == native || "$name" == lite ]];then opt=-O2;fi
 source=probe.cpp
 if [ "$name" = commission ];then opt="-Os -fno-inline -fno-ipa-cp -mcall-prologues -mrelax -flto";source=combined.cpp;fi
 avr-g++ ${OPT:-$opt} -Wall -Wextra -std=gnu++11 -mmcu=atmega328p -DMODE=$mode -DF_CPU=16000000UL -fno-exceptions -ffunction-sections -fdata-sections -Wl,--gc-sections "$source" -o "$p.elf"
 avr-size "$p.elf" |tee ../results/probe_$name.txt
 avr-objcopy -O binary -R .eeprom "$p.elf" "$p.bin"
 avr-nm -S "$p.elf" > "$p.sym"
 prefix=$name
 if [[ "$name" == native || "$name" == compact ]];then prefix=lite;fi
 node probe.cjs "$name" traces/"$prefix"_*.gz
done
