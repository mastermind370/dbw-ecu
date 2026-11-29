#!/usr/bin/env bash
# Compiles all firmware sources for ATmega328P with clang's AVR backend
# (16-bit int, 8-bit target) to catch width/format bugs before flashing.
# This is a CHECK only: the real UNO image is built by `make build`.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=build/avrcheck
mkdir -p "$OUT"
FLAGS="--target=avr -mmcu=atmega328p -ffreestanding -Os -Wall -Wextra -Werror -Wformat=2 -Ihost/avrcheck"
n=0
for f in firmware/dbw_ecu/src/logic/*.c; do
  clang $FLAGS -std=c99 -Wconversion -c "$f" -o "$OUT/$(basename "$f").o"; n=$((n+1))
done
for f in firmware/dbw_ecu/src/app/*.cpp firmware/dbw_ecu/src/drivers/*.cpp; do
  clang++ $FLAGS -std=c++11 -fno-exceptions -fno-rtti -c "$f" -o "$OUT/$(basename "$f").o"; n=$((n+1))
done
echo "avrcheck: $n files compiled for ATmega328P (clang AVR backend), 0 warnings"
