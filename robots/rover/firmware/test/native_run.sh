#!/usr/bin/env bash
# Build and run the rover native tests with plain g++ (no PlatformIO needed),
# against firmware/common (shared core) and lib/rover_core. `pio test -e native`
# runs the same sources against real Unity.
set -euo pipefail
cd "$(dirname "$0")/.."
COMMON=../../../firmware/common
OUT="${OUT_DIR:-${TMPDIR:-/tmp}/rover_native_tests}"
mkdir -p "$OUT"
CXX="${CXX:-g++}"
FLAGS=(-std=c++17 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -DNATIVE_TEST
       -I$COMMON/test/support/unity_shim -I$COMMON/test/support
       -I$COMMON/lib/fwp1/src -I$COMMON/lib/params_core/src -I$COMMON/lib/safety_core/src
       -I$COMMON/lib/imu_mpu6050/src -I$COMMON/lib/board_pins_common/src -I$COMMON/lib/setup_skills/src
       -Ilib/rover_core/src)
LIBS=($COMMON/lib/fwp1/src/fwp1.cpp $COMMON/lib/params_core/src/params_core.cpp
      $COMMON/lib/safety_core/src/safety_core.cpp
      $COMMON/lib/setup_skills/src/setup_skills.cpp
      lib/rover_core/src/rover_params.cpp lib/rover_core/src/skid_steer.cpp lib/rover_core/src/rover_supervisor.cpp
      lib/rover_core/src/rover_skills.cpp)
status=0
for suite in test/test_*/; do
  name="$(basename "$suite")"
  echo "=== $name ==="
  "$CXX" "${FLAGS[@]}" "$suite"/*.cpp "${LIBS[@]}" -lm -o "$OUT/$name"
  if ! "$OUT/$name"; then status=1; fi
  echo
done
echo "=== board_pins static checks ==="
printf '#include "board_pins.h"\nint main(){return 0;}\n' > "$OUT/bp.cpp"
if "$CXX" -std=c++17 -fsyntax-only -Wall -Wextra -Werror -Isrc -I$COMMON/lib/board_pins_common/src \
     -DCONFIG_IDF_TARGET_ESP32S3 "$OUT/bp.cpp"; then echo "board_pins ESP32S3: OK"; else echo "board_pins ESP32S3: FAIL"; status=1; fi
if "$CXX" -std=c++17 -fsyntax-only -Isrc -I$COMMON/lib/board_pins_common/src -DCONFIG_IDF_TARGET_ESP32S3 \
     -DPIN_STBY=33 "$OUT/bp.cpp" 2>/dev/null; then
  echo "board_pins PSRAM-pin check: FAIL (not detected)"; status=1
else
  echo "board_pins PSRAM-pin check: OK (rejected as expected)"
fi
echo
if [ $status -eq 0 ]; then echo "ALL ROVER NATIVE TESTS PASSED"; else echo "ROVER NATIVE TESTS FAILED"; fi
exit $status
