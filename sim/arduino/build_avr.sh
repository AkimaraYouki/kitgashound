#!/usr/bin/env bash
# arduino-cli 없이 우노(ATmega328P) 로 스케치 빌드 + 크기 (Arduino IDE 와 같은 -Os·LTO·gc-sections).
#   arduino/build_avr.sh arduino/mission        → build_<이름>/<이름>.hex, 플래시·SRAM 사용량
set -euo pipefail
SK=$(realpath "$1"); NAME=$(basename "$SK")
A=~/.arduino15/packages/arduino
GCC=$A/tools/avr-gcc/7.3.0-atmel3.6.1-arduino7/bin
CORE=$A/hardware/avr/1.8.8/cores/arduino; VAR=$A/hardware/avr/1.8.8/variants/standard; LIB=$A/hardware/avr/1.8.8/libraries
OUT=$(dirname "$SK")/build_$NAME; rm -rf "$OUT"; mkdir -p "$OUT/core"
DEF="-mmcu=atmega328p -DF_CPU=16000000L -DARDUINO=10819 -DARDUINO_AVR_UNO -DARDUINO_ARCH_AVR"
INC="-I$CORE -I$VAR -I$LIB/Wire/src -I$SK"
CXX="$GCC/avr-g++ -c -g -Os -w -std=gnu++11 -fpermissive -fno-exceptions -ffunction-sections -fdata-sections -fno-threadsafe-statics -Wno-error=narrowing -flto $DEF $INC"
CC="$GCC/avr-gcc -c -g -Os -w -std=gnu11 -ffunction-sections -fdata-sections -flto -fno-fat-lto-objects $DEF $INC"
AS="$GCC/avr-gcc -c -g -x assembler-with-cpp -flto $DEF $INC"
for f in "$CORE"/*.c; do $CC "$f" -o "$OUT/core/$(basename "$f").o"; done
for f in "$CORE"/*.cpp; do $CXX "$f" -o "$OUT/core/$(basename "$f").o"; done
for f in "$CORE"/*.S; do $AS "$f" -o "$OUT/core/$(basename "$f").o"; done
$GCC/avr-gcc-ar rcs "$OUT/core.a" "$OUT"/core/*.o
$CXX "$LIB/Wire/src/Wire.cpp" -o "$OUT/Wire.o"
$CC "$LIB/Wire/src/utility/twi.c" -o "$OUT/twi.o"
{ echo '#include <Arduino.h>'; cat "$SK/$NAME.ino"; } > "$OUT/$NAME.ino.cpp"
$CXX "$OUT/$NAME.ino.cpp" -o "$OUT/$NAME.o"
$GCC/avr-gcc -w -Os -g -flto -fuse-linker-plugin -Wl,--gc-sections -mmcu=atmega328p -o "$OUT/$NAME.elf" "$OUT/$NAME.o" "$OUT/Wire.o" "$OUT/twi.o" "$OUT/core.a" -lm
$GCC/avr-objcopy -O ihex -R .eeprom "$OUT/$NAME.elf" "$OUT/$NAME.hex"
read TEXT DATA BSS <<<"$($GCC/avr-size "$OUT/$NAME.elf" | awk 'NR==2{print $1, $2, $3}')"
FLASH=$((TEXT + DATA)); RAM=$((DATA + BSS))
echo "플래시 $FLASH / 32256 B ($((FLASH * 100 / 32256)) %), 전역 SRAM $RAM / 2048 B ($((RAM * 100 / 2048)) %), 스택·지역 변수 남은 $((2048 - RAM)) B"
echo "hex: $OUT/$NAME.hex"
