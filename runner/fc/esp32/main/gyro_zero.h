/* Is a second's average of the gyro, taken at power-up, its offset? Only if the drone stood still: shaken, the readings
 * spread (var); turned slowly and steadily (hanging on a rope), they don't, and the turn would be taken for the offset:
 * the drone then "turns" the other way whenever it stands still. An offset moves by a few °/s with temperature at most,
 * so an average far from the calibrated one (gyro_bias=, not all 0) is a turn. Not calibrated, that can't be told. */
#ifndef LIFTLAB_GYRO_ZERO_H
#define LIFTLAB_GYRO_ZERO_H
#include <math.h>
#define GYRO_ZERO_VAR 3e-4            /* (rad/s)², the three axes' variances summed */
#define GYRO_ZERO_FAR 0.0524f         /* rad/s (3 °/s) from the calibrated offset */
enum { GYRO_ZERO_OK, GYRO_ZERO_MOVING, GYRO_ZERO_TURNING };
static inline int gyro_zero_saved(const float saved[3]) { return saved[0] != 0 || saved[1] != 0 || saved[2] != 0; }
/* mean: as the chip reads it, no offset taken off (gyro_bias= is the same). */
static inline int gyro_zero_judge(const float mean[3], double var, const float saved[3]) {
  if (!(var < GYRO_ZERO_VAR)) return GYRO_ZERO_MOVING;
  if (!gyro_zero_saved(saved)) return GYRO_ZERO_OK;
  const float x = mean[0] - saved[0], y = mean[1] - saved[1], z = mean[2] - saved[2];
  return sqrtf(x * x + y * y + z * z) <= GYRO_ZERO_FAR ? GYRO_ZERO_OK : GYRO_ZERO_TURNING;
}
#endif
