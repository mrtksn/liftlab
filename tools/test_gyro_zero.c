/* The gyro's offset at power-up (runner/fc/esp32/main/gyro_zero.h): taken still, refused shaken or turned steadily.
 *   cc -Irunner/fc tools/test_gyro_zero.c -lm -o /tmp/test-gyro-zero && /tmp/test-gyro-zero */
#include <stdio.h>
#include "esp32/main/gyro_zero.h"
static int fails;
static void check(int ok, const char *what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); fails += !ok; }
int main(void) {
  const float r = 3.14159265f / 180, saved[3] = { -0.055636f, -0.009421f, 0.014364f }, none[3] = { 0 };   /* (a real drone's) */
  const float still[3] = { -3.24f * r, -0.57f * r, 0.84f * r }, rope[3] = { -2.04f * r, -1.15f * r, -7.78f * r };   /* its two starts in the log */
  const float warm[3] = { -1.4f * r, 0.6f * r, 2.4f * r }, nan[3] = { NAN, 0, 0 };
  check(gyro_zero_judge(still, 2e-6, saved) == GYRO_ZERO_OK, "standing still: measured");
  check(gyro_zero_judge(rope, 2e-5, saved) == GYRO_ZERO_TURNING, "turning 8.7 deg/s on a rope: refused");
  check(gyro_zero_judge(warm, 2e-6, saved) == GYRO_ZERO_OK, "2.7 deg/s from the calibration (temperature): measured");
  check(gyro_zero_judge(still, 1e-3, saved) == GYRO_ZERO_MOVING, "shaken: refused");
  check(gyro_zero_judge(rope, 2e-5, none) == GYRO_ZERO_OK, "not calibrated: nothing to compare with, measured as before");
  check(gyro_zero_judge(nan, 2e-6, saved) != GYRO_ZERO_OK && gyro_zero_judge(still, NAN, saved) != GYRO_ZERO_OK, "not a number: refused");
  check(gyro_zero_saved(saved) && !gyro_zero_saved(none), "calibrated or not");
  puts(fails ? "FAILED" : "The gyro's offset at power-up: passed"); return fails != 0;
}
