#!/bin/bash
# Compile un sketch Arduino pour Arduino Nano (ATmega328P) comme l'IDE Arduino.
# usage : build_avr.sh <dossier_sketch> <dossier_sortie>
set -e
SK=$(realpath "$1"); OUT=$(realpath -m "$2"); mkdir -p "$OUT"; rm -f "$OUT"/*.o
CORE=${ARDUINO_CORE:-$HOME/ArduinoCore-avr}   # git clone https://github.com/arduino/ArduinoCore-avr
INC="-I$CORE/cores/arduino -I$CORE/variants/eightanaloginputs -I$CORE/libraries/Wire/src -I$CORE/libraries/Wire/src/utility -I$SK"
DEF="-mmcu=atmega328p -DF_CPU=16000000L -DARDUINO=10819 -DARDUINO_AVR_NANO -DARDUINO_ARCH_AVR"
CF="-c -g -Os -Wall -Wextra -ffunction-sections -fdata-sections -flto -MMD"
CXXF="$CF -std=gnu++11 -fpermissive -fno-exceptions -fno-threadsafe-statics -Wno-error=narrowing"
objs=()
# sketch : le .ino devient un .cpp précédé de #include <Arduino.h>
for ino in "$SK"/*.ino; do { echo '#include <Arduino.h>'; echo "#line 1 \"$ino\""; cat "$ino"; } > "$OUT/sketch_ino.cpp"; done
for f in "$OUT/sketch_ino.cpp" "$SK"/*.cpp; do o="$OUT/$(basename "$f").o"; avr-g++ $CXXF $DEF $INC "$f" -o "$o" 2>>"$OUT/warnings.txt"; objs+=("$o"); done
for f in "$SK"/*.c; do [ -e "$f" ] || continue; o="$OUT/$(basename "$f").o"; avr-gcc $CF -std=gnu11 $DEF $INC "$f" -o "$o" 2>>"$OUT/warnings.txt"; objs+=("$o"); done
# bibliothèque Wire + cœur Arduino
for f in $CORE/libraries/Wire/src/*.cpp $CORE/libraries/Wire/src/utility/*.c $CORE/cores/arduino/*.c $CORE/cores/arduino/*.cpp $CORE/cores/arduino/*.S; do
  o="$OUT/core_$(basename "$f").o"
  case "$f" in *.S) avr-gcc -c -g -x assembler-with-cpp -flto $DEF $INC "$f" -o "$o";;
               *.c) avr-gcc $CF -w -std=gnu11 $DEF $INC "$f" -o "$o";;
               *) avr-g++ $CXXF -w $DEF $INC "$f" -o "$o";; esac
  objs+=("$o")
done
avr-gcc -w -Os -g -flto -fuse-linker-plugin -Wl,--gc-sections -mmcu=atmega328p -o "$OUT/firmware.elf" "${objs[@]}" -lm
avr-objcopy -O ihex -R .eeprom "$OUT/firmware.elf" "$OUT/firmware.hex"
avr-size -A "$OUT/firmware.elf" | awk '/^.text|^.data|^.bss/{s[$1]=$2} END{printf "FLASH %d octets (%.1f %% de 30720)  RAM statique %d octets (%.1f %% de 2048)\n", s[".text"]+s[".data"], (s[".text"]+s[".data"])*100/30720, s[".data"]+s[".bss"], (s[".data"]+s[".bss"])*100/2048}'
