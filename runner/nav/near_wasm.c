/* near_core.c for the page (js/near.js): the simulated Pi's, and what the 3D view shows. Built by nav/build_wasm.sh. */
#include "near_core.h"
#define EXPORT(n) __attribute__((export_name(n)))
static near_map M; static char txt[2048]; static float out[NEAR_FLOATS];
EXPORT("txt_ptr") char *txt_ptr(void) { return txt; }
EXPORT("txt_cap") int txt_cap(void) { return (int)sizeof txt; }
EXPORT("out_ptr") float *out_ptr(void) { return out; }
EXPORT("flat_ptr") uint8_t *flat_ptr(void) { return M.flat; }
EXPORT("init") void init(void) { near_init(&M); }
EXPORT("line") int line(double t) { txt[sizeof txt - 1] = 0; return near_line(&M, txt, t); }
EXPORT("step") int step(float x, float y, float z, float c, float s, double t) { near_out O; near_step(&M, x, y, z, c, s, t, &O); near_floats(&O, out); return O.have; }
/* the slice it flies in: where its first cell is, and the way's next point */
EXPORT("at") float at(int k) { return k == 0 ? (float)M.ox : k == 1 ? (float)M.oy : k == 2 ? M.cell : k == 3 ? M.wx : k == 4 ? M.wy : k == 5 ? (float)M.show[0] : k == 6 ? (float)M.lines : 0; }
void *memset(void *d, int c, unsigned long n) { uint8_t *a = d; while (n--) *a++ = (uint8_t)c; return d; }
void *memcpy(void *d, const void *s, unsigned long n) { uint8_t *a = d; const uint8_t *b = s; while (n--) *a++ = *b++; return d; }
