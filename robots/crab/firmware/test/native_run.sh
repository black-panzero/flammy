#!/usr/bin/env bash
# Build and run the crab native unit tests with plain g++ (no PlatformIO needed).
# Uses test/support/unity_shim (a Unity-compatible subset). With PlatformIO installed,
# `pio test -e native` runs the same sources against real Unity.
#   test/gen_gait_reference.py regenerates test/data/gait_reference.json from the sim.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="${OUT_DIR:-${TMPDIR:-/tmp}/crab_native_tests}"
mkdir -p "$OUT"
CXX="${CXX:-g++}"
COMMON=../../../firmware/common/lib   # shared core (params_core is pure C++)
FLAGS=(-std=c++17 -O1 -g -Wall -Wextra -Werror -Wno-unused-function -DNATIVE_TEST
       -Itest/support/unity_shim -Itest/support
       -Ilib/ik/src -Ilib/gait/src -Ilib/sts3215/src -Ilib/crab_state/src -Ilib/crab_moves/src -I$COMMON/params_core/src -I$COMMON/setup_skills/src)
LIBS=(lib/ik/src/crab_ik.cpp lib/gait/src/crab_gait.cpp lib/sts3215/src/sts3215.cpp
      lib/crab_state/src/crab_state.cpp lib/crab_state/src/crab_params.cpp lib/crab_moves/src/crab_moves.cpp
      lib/crab_state/src/crab_skills.cpp $COMMON/setup_skills/src/setup_skills.cpp
      $COMMON/params_core/src/params_core.cpp)
status=0
for suite in test/test_*/; do
  name="$(basename "$suite")"
  echo "=== $name ==="
  "$CXX" "${FLAGS[@]}" "$suite"/*.cpp "${LIBS[@]}" -lm -o "$OUT/$name"
  if ! "$OUT/$name"; then status=1; fi
  echo
done
# board_pins.h has no Arduino dependency: compile-time pin map checks.
echo "=== board_pins static checks ==="
printf '#include "board_pins.h"\nint main(){return 0;}\n' > "$OUT/bp.cpp"
if "$CXX" -std=c++17 -fsyntax-only -Wall -Wextra -Werror -Isrc -I$COMMON/board_pins_common/src -DCONFIG_IDF_TARGET_ESP32S3 "$OUT/bp.cpp"; then
  echo "board_pins ESP32S3: OK"
else
  echo "board_pins ESP32S3: FAIL"; status=1
fi
if "$CXX" -std=c++17 -fsyntax-only -Isrc -I$COMMON/board_pins_common/src -DCONFIG_IDF_TARGET_ESP32S3 -DPIN_LED=17 "$OUT/bp.cpp" 2>/dev/null; then
  echo "board_pins duplicate-pin check: FAIL (not detected)"; status=1
else
  echo "board_pins duplicate-pin check: OK (rejected as expected)"
fi
echo
if [ $status -eq 0 ]; then echo "ALL NATIVE TESTS PASSED"; else echo "NATIVE TESTS FAILED"; fi
exit $status
