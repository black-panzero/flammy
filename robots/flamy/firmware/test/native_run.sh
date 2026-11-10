#!/usr/bin/env bash
# Build and run the native unit tests with plain g++ (no PlatformIO needed).
# Uses test/support/unity_shim (a Unity-compatible subset). With PlatformIO
# installed, `pio test -e native` runs the same sources against real Unity.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="${OUT_DIR:-${TMPDIR:-/tmp}/flamy_native_tests}"
mkdir -p "$OUT"
CXX="${CXX:-g++}"
FLAGS=(-std=c++17 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -DNATIVE_TEST
       -Itest/support/unity_shim -Itest/support
       -Ilib/fwp1/src -Ilib/params/src -Ilib/controller/src -Ilib/safety/src
       -Ilib/imu_math/src -Ilib/motor_math/src -Ilib/skills/src)
LIBS=(lib/fwp1/src/fwp1.cpp lib/params/src/param_table.cpp
      lib/controller/src/controller.cpp lib/safety/src/safety.cpp
      lib/skills/src/skills.cpp)
status=0
for suite in test/test_*/; do
  name="$(basename "$suite")"
  echo "=== $name ==="
  "$CXX" "${FLAGS[@]}" "$suite"/*.cpp "${LIBS[@]}" -lm -o "$OUT/$name"
  if ! "$OUT/$name"; then status=1; fi
  echo
done
# Compile-time pin map checks (board_pins.h has no Arduino dependency).
echo "=== board_pins static checks ==="
printf '#include "board_pins.h"\nint main(){return 0;}\n' > "$OUT/bp.cpp"
for t in ESP32 ESP32S3 ESP32C3 ESP32S2; do
  for m in FLAMY_MOTOR_STEPPER FLAMY_MOTOR_DC; do
    if "$CXX" -std=c++17 -fsyntax-only -Wall -Wextra -Werror -Isrc -DCONFIG_IDF_TARGET_$t -D$m "$OUT/bp.cpp"; then
      echo "board_pins $t $m: OK"
    else
      echo "board_pins $t $m: FAIL"; status=1
    fi
  done
done
# Negative case: robot.yaml's esp32s2 led:15 collides with en:15 and must be rejected.
if "$CXX" -std=c++17 -fsyntax-only -Isrc -DCONFIG_IDF_TARGET_ESP32S2 -DPIN_LED=15 "$OUT/bp.cpp" 2>/dev/null; then
  echo "board_pins duplicate-pin check: FAIL (not detected)"; status=1
else
  echo "board_pins duplicate-pin check: OK (rejected as expected)"
fi
echo
if [ $status -eq 0 ]; then echo "ALL NATIVE TESTS PASSED"; else echo "NATIVE TESTS FAILED"; fi
exit $status
