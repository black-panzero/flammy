// Minimal Unity-compatible shim so the same test sources build with plain g++
// (test/native_run.sh) and with PlatformIO's real Unity (`pio test -e native`).
// Only the subset of the Unity API used by our tests is provided.
#pragma once

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace unity_shim {
inline int& failures() { static int f = 0; return f; }
inline int& tests() { static int t = 0; return t; }
inline bool& cur_failed() { static bool b = false; return b; }
inline const char*& cur_name() { static const char* n = ""; return n; }
inline void fail(const char* file, int line, const char* msg) {
  if (!cur_failed()) failures()++;
  cur_failed() = true;
  printf("%s:%d:%s:FAIL: %s\n", file, line, cur_name(), msg);
}
}  // namespace unity_shim

void setUp(void);
void tearDown(void);

#define UNITY_BEGIN() (unity_shim::failures() = 0, unity_shim::tests() = 0, 0)
#define UNITY_END()                                                                   \
  (printf("\n-----------------------\n%d Tests %d Failures 0 Ignored\n%s\n",           \
          unity_shim::tests(), unity_shim::failures(),                                \
          unity_shim::failures() ? "FAIL" : "OK"),                                    \
   unity_shim::failures())

#define RUN_TEST(fn)                                                                  \
  do {                                                                                \
    unity_shim::tests()++;                                                            \
    unity_shim::cur_failed() = false;                                                 \
    unity_shim::cur_name() = #fn;                                                     \
    setUp();                                                                          \
    fn();                                                                             \
    tearDown();                                                                       \
    if (!unity_shim::cur_failed()) printf("%s:%d:%s:PASS\n", __FILE__, __LINE__, #fn); \
  } while (0)

#define TEST_FAIL_MESSAGE(msg)                       \
  do {                                               \
    unity_shim::fail(__FILE__, __LINE__, msg);       \
    return;                                          \
  } while (0)

#define TEST_ASSERT_TRUE_MESSAGE(c, msg) \
  do {                                   \
    if (!(c)) TEST_FAIL_MESSAGE(msg);    \
  } while (0)
#define TEST_ASSERT_TRUE(c) TEST_ASSERT_TRUE_MESSAGE((c), "expected TRUE: " #c)
#define TEST_ASSERT_FALSE(c) TEST_ASSERT_TRUE_MESSAGE(!(c), "expected FALSE: " #c)
#define TEST_ASSERT_FALSE_MESSAGE(c, msg) TEST_ASSERT_TRUE_MESSAGE(!(c), msg)

#define TEST_ASSERT_EQUAL_INT_MESSAGE(e, a, msg)                                     \
  do {                                                                               \
    long long _e = (long long)(e), _a = (long long)(a);                              \
    if (_e != _a) {                                                                  \
      char _b[256];                                                                  \
      snprintf(_b, sizeof _b, "expected %lld got %lld (%s)", _e, _a, msg);           \
      TEST_FAIL_MESSAGE(_b);                                                         \
    }                                                                                \
  } while (0)
#define TEST_ASSERT_EQUAL_INT(e, a) TEST_ASSERT_EQUAL_INT_MESSAGE(e, a, #a)
#define TEST_ASSERT_EQUAL_UINT8(e, a) TEST_ASSERT_EQUAL_INT_MESSAGE(e, a, #a)
#define TEST_ASSERT_EQUAL_HEX16(e, a) TEST_ASSERT_EQUAL_INT_MESSAGE(e, a, #a)

#define TEST_ASSERT_FLOAT_WITHIN_MESSAGE(d, e, a, msg)                               \
  do {                                                                               \
    double _d = (d), _e = (e), _a = (a);                                             \
    if (!(fabs(_e - _a) <= _d)) {                                                    \
      char _b[256];                                                                  \
      snprintf(_b, sizeof _b, "expected %g +/- %g got %g (%s)", _e, _d, _a, msg);    \
      TEST_FAIL_MESSAGE(_b);                                                         \
    }                                                                                \
  } while (0)
#define TEST_ASSERT_FLOAT_WITHIN(d, e, a) TEST_ASSERT_FLOAT_WITHIN_MESSAGE(d, e, a, #a)

#define TEST_ASSERT_EQUAL_STRING_MESSAGE(e, a, msg)                                  \
  do {                                                                               \
    if (strcmp((e), (a)) != 0) {                                                     \
      char _b[256];                                                                  \
      snprintf(_b, sizeof _b, "expected '%s' got '%s' (%s)", (e), (a), msg);         \
      TEST_FAIL_MESSAGE(_b);                                                         \
    }                                                                                \
  } while (0)
#define TEST_ASSERT_EQUAL_STRING(e, a) TEST_ASSERT_EQUAL_STRING_MESSAGE(e, a, #a)

#define TEST_ASSERT_EQUAL_MEMORY_MESSAGE(e, a, n, msg)                               \
  do {                                                                               \
    if (memcmp((e), (a), (n)) != 0) TEST_FAIL_MESSAGE(msg);                          \
  } while (0)
