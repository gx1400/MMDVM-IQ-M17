#!/bin/sh
# Build and run the M17 loopback test. Needs only a C++11 compiler (no SoapySDR
# or mosquitto). The M17 sources are copied next to the stub Globals.h so that
# their #include "Globals.h" picks up the stub.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
BUILD=$(mktemp -d)
trap 'rm -rf "$BUILD"' EXIT

cp "$ROOT"/M17Defines.h "$ROOT"/M17RX.h "$ROOT"/M17RX.cpp "$ROOT"/M17TX.h "$ROOT"/M17TX.cpp \
   "$ROOT"/Config.h "$ROOT"/Log.h "$ROOT"/RingBuffer.h "$ROOT"/Utils.h "$ROOT"/Utils.cpp \
   "$ROOT"/arm_math_rpi.h "$ROOT"/arm_math_rpi.cpp "$ROOT"/FDUDC.h "$ROOT"/FDUDC.cpp "$BUILD"/
cp "$HERE"/Globals.h "$HERE"/M17Loopback.cpp "$BUILD"/

${CXX:-c++} -O2 -std=c++11 -Wall -fpermissive -Wno-narrowing -Wno-strict-aliasing -DARM_MATH_RPI \
  -o "$BUILD"/m17loopback \
  "$BUILD"/M17Loopback.cpp "$BUILD"/M17RX.cpp "$BUILD"/M17TX.cpp "$BUILD"/Utils.cpp "$BUILD"/arm_math_rpi.cpp "$BUILD"/FDUDC.cpp -lm

"$BUILD"/m17loopback
