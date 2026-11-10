#!/usr/bin/env bash
# Build and run the firmware/common native tests with plain g++ (no PlatformIO
# needed), using test/support/unity_shim. `pio test -e native` (run in
# firmware/common) builds the same sources against real Unity.
#   test_fwp1         every protocol/test_vectors.json vector byte-for-byte + COBS + CRC
#   test_safety_core  safety core via a minimal robot, params_core
# Also: board_pins_common syntax per target and the robot.yaml <-> platformio.ini env check.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="${OUT_DIR:-${TMPDIR:-/tmp}/px_common_native_tests}"
mkdir -p "$OUT"
CXX="${CXX:-g++}"
FLAGS=(-std=c++17 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -DNATIVE_TEST
       -Itest/support/unity_shim -Itest/support
       -Ilib/fwp1/src -Ilib/params_core/src -Ilib/safety_core/src -Ilib/imu_mpu6050/src
       -Ilib/board_pins_common/src)
LIBS=(lib/fwp1/src/fwp1.cpp lib/params_core/src/params_core.cpp lib/params_core/src/params_nvs.cpp
      lib/safety_core/src/safety_core.cpp lib/imu_mpu6050/src/imu_mpu6050.cpp)
status=0
for suite in test/test_*/; do
  name="$(basename "$suite")"
  echo "=== $name ==="
  "$CXX" "${FLAGS[@]}" "$suite"/*.cpp "${LIBS[@]}" -lm -o "$OUT/$name"
  if ! "$OUT/$name"; then status=1; fi
  echo
done
echo "=== board_pins_common static checks ==="
printf '#include "board_pins_common.h"\nconstexpr int a[] = {4, 5, -1, -1};\nstatic_assert(px_pins::no_duplicates(a), "");\nstatic_assert(px_pins::all_allowed(a), "");\nint main(){return 0;}\n' > "$OUT/bpc.cpp"
for t in ESP32 ESP32S3 ESP32C3 ESP32S2; do
  if "$CXX" -std=c++17 -fsyntax-only -Wall -Wextra -Werror -Ilib/board_pins_common/src -DCONFIG_IDF_TARGET_$t "$OUT/bpc.cpp"; then
    echo "board_pins_common $t: OK"
  else
    echo "board_pins_common $t: FAIL"; status=1
  fi
done
printf '#include "board_pins_common.h"\nconstexpr int a[] = {8, 8};\nstatic_assert(px_pins::no_duplicates(a), "");\nint main(){return 0;}\n' > "$OUT/bpd.cpp"
if "$CXX" -std=c++17 -fsyntax-only -Ilib/board_pins_common/src "$OUT/bpd.cpp" 2>/dev/null; then
  echo "board_pins_common duplicate check: FAIL (not detected)"; status=1
else
  echo "board_pins_common duplicate check: OK (rejected as expected)"
fi
echo
echo "=== robot.yaml workspace.firmware.envs vs platformio.ini ==="
if ! python3 test/check_envs.py; then status=1; fi
echo
if [ $status -eq 0 ]; then echo "ALL COMMON NATIVE TESTS PASSED"; else echo "COMMON NATIVE TESTS FAILED"; fi
exit $status
