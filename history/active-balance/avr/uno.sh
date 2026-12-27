#!/usr/bin/env bash
# Pass an extracted Arduino AVR Boards package (tested with 1.8.8).
set -eu
root="$(cd "${1:?Path to the extracted Arduino AVR platform required}" && pwd)"
core="$root/cores/arduino"
cd "$(dirname "$0")"
dir="../build/uno"
mkdir -p "$dir"
flags=(-I"$core" -I"$root/variants/standard" -DF_CPU=16000000UL -DARDUINO=10819 -DARDUINO_AVR_UNO -DARDUINO_ARCH_AVR -Os -ffunction-sections -fdata-sections -flto -mmcu=atmega328p)
cpp=(-std=gnu++11 -fno-exceptions -fno-threadsafe-statics)
objects=()
for f in "$core"/*.c "$core"/*.cpp "$core"/*.S; do
  target="$dir/$(basename "$f").o"
  case "$f" in
      *.cpp) avr-g++ "${flags[@]}" "${cpp[@]}" -c "$f" -o "$target";;
      *.c) avr-gcc -std=gnu11 "${flags[@]}" -c "$f" -o "$target";;
      *.S) avr-gcc -x assembler-with-cpp "${flags[@]}" -c "$f" -o "$target";;
  esac
  objects+=("$target")
done
avr-gcc-ar rcs "$dir/core.a" "${objects[@]}"
for name in cal adaptive compact lite;do
 opt=-Os
 case "$name" in
   cal) mode=4;; compact) mode=6;; lite) mode=6;opt=-O2;; adaptive) mode=3;;
 esac
 avr-g++ "${flags[@]}" "${cpp[@]}" "$opt" -DMODE="$mode" -c uno.cpp -o "$dir/uno.o"
 avr-gcc "$opt" -flto -fuse-linker-plugin -mmcu=atmega328p -Wl,--gc-sections "$dir/uno.o" "$dir/core.a" -lm -o "$dir/$name.elf"
done
avr-g++ "${flags[@]}" "${cpp[@]}" -fno-inline -fno-ipa-cp -mcall-prologues -mrelax commission.cpp -Wl,--gc-sections "$dir/core.a" -lm -o "$dir/commission.elf"
avr-size "$dir"/*.elf |tee ../results/uno.txt
