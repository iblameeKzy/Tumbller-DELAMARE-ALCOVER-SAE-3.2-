#!/bin/bash
# Compile le simulateur avec un firmware : construire.sh <dossier_sketch> <binaire_sortie>
# Les bibliothèques matérielles du sketch sont ignorées (remplacées par mock/).
set -e
SK=$(realpath "$1"); OUT=$(realpath -m "$2"); ICI=$(dirname "$(realpath "$0")")
TMP=$(mktemp -d)
LIBS="Adafruit_NeoPixel I2Cdev MPU6050 MsTimer2 PinChangeInt helper_3dmath"
for f in "$SK"/*.h "$SK"/*.cpp; do
  b=$(basename "$f"); skip=0
  for l in $LIBS; do [[ "$b" == "$l".* ]] && skip=1; done
  [ $skip = 0 ] && cp "$f" "$TMP/"
done
for ino in "$SK"/*.ino; do { echo '#include <Arduino.h>'; cat "$ino"; } > "$TMP/sketch_ino.cpp"; done
g++ -std=gnu++11 -O1 -g -fpermissive -w -DARDUINO=10819 -I"$ICI/mock" -I"$TMP" "$TMP"/*.cpp "$ICI/simulateur.cpp" -o "$OUT" -lm
rm -rf "$TMP"
