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
for name in fourfit onefit single four pid lqr rls commission1 commission4; do
 mode=$(awk -v n="$name" '$1==n {print $2}' modes)
 source=uno.cpp
 opt=(-O2)
 if [[ $mode -ge 14 ]];then source=commission.cpp; opt=(-Os -fno-inline -fno-ipa-cp -mcall-prologues -mrelax); fi
 avr-g++ "${flags[@]}" "${cpp[@]}" "${opt[@]}" -DMODE="$mode" "$source" -Wl,--gc-sections "$dir/core.a" -lm -o "$dir/$name.elf"
done
avr-size "$dir"/[cfloprs]*.elf |tee ../results/uno.txt
for name in Commission Balance Capacity Loaded Motion; do
    avr-g++ "${flags[@]}" "${cpp[@]}" -I../Tiltrum/src -x c++ ../Tiltrum/examples/"$name"/"$name".ino \
      -x none -Wl,--gc-sections "$dir/core.a" -lm -o "$dir/example$name.elf"
done
avr-size "$dir"/example*.elf |tee ../results/examples.txt
avr-g++ "${flags[@]}" "${cpp[@]}" -O2 load_controller.cpp -Wl,--gc-sections "$dir/core.a" -lm -o "$dir/gated.elf"
avr-size "$dir"/gated.elf |tee ../results/gated.txt
avr-g++ "${flags[@]}" "${cpp[@]}" motion_link.cpp -Wl,--gc-sections "$dir/core.a" -lm -o "$dir/motion_link.elf"
avr-size "$dir"/motion_link.elf | tee ../results/motion_link.txt
