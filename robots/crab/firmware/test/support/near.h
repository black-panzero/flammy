// Double-precision closeness checks that behave the same with the g++ unity shim and with real
// Unity under `pio test` (Unity's TEST_ASSERT_FLOAT_WITHIN compares in single precision, which
// cannot express the 1e-9 parity tolerances used here).
#pragma once

#include <math.h>
#include <stdio.h>

#define EXPECT_NEAR_MSG(tol, expected, actual, msg)                                         \
  do {                                                                                      \
    const double _t = (tol), _e = (expected), _a = (actual);                                \
    if (!(fabs(_e - _a) <= _t)) {                                                           \
      char _b[256];                                                                         \
      snprintf(_b, sizeof _b, "expected %.12g +/- %.3g got %.12g (%.100s)", _e, _t, _a, msg);   \
      TEST_FAIL_MESSAGE(_b);                                                                \
    }                                                                                       \
  } while (0)
#define EXPECT_NEAR(tol, expected, actual) EXPECT_NEAR_MSG(tol, expected, actual, #actual)
