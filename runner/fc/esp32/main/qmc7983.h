#ifndef LIFTLAB_QMC7983_H
#define LIFTLAB_QMC7983_H
#include <stdint.h>

/* QST QMC7983 compass (mag=2): the QMC5883L's registers, with 0x32 in register 0x0D, at 0x2D (or 0x2C).
 * Started continuous at 10 Hz, ±8 G, 64× oversampling (0x09 = 0xD1) with the SET/RESET period 0x0B = 1: faster, or
 * with more oversampling, a salvaged robot-vacuum board's readings broke up. X, Y, Z from 0x00, little-endian,
 * 30 LSB per µT. Measured on that board (signal workbench, 2026-12-12): it wants a read at least every ~150 ms; left
 * longer it NACKs a while (answering only an address probe), and after a few seconds falls back to standby (0x09
 * reads 0). Its status register never shows data-ready; −32768 on every axis is no data. */
enum { LB_QMC7983_ID_REG = 0x0D, LB_QMC7983_ID = 0x32, LB_QMC7983_CTRL = 0x09, LB_QMC7983_RUN = 0xD1, LB_QMC7983_PERIOD = 0x0B,
       LB_QMC7983_READ = 10 };   /* bytes read from 0x00: X, Y, Z, status, temperature, control */

/* Those ten bytes: 1 and the field in µT; 0 no data (none yet, or over the range); -1 the chip is in standby (start
 * it again). */
static inline int lb_qmc7983_field(const uint8_t b[LB_QMC7983_READ], float ut[3]) {
  if (!(b[9] & 3)) return -1;
  int16_t v[3];
  for (int i = 0; i < 3; i++) v[i] = (int16_t)(uint16_t)(b[2 * i] | b[2 * i + 1] << 8);
  if ((v[0] == -32768 && v[1] == -32768 && v[2] == -32768) || (b[6] & 2)) return 0;
  for (int i = 0; i < 3; i++) ut[i] = v[i] / 30.0f;
  return 1;
}
#endif
