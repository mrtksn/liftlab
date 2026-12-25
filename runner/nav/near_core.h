/*
 * What is around the drone, for its own decisions: a small light map that a base on the ground makes from the drone's
 * pictures (survey/live_map.py) and sends as it flies, and the answers the program flies by: how far it is free in each
 * direction, how near the nearest thing is, and the way to a goal. The same C on the Pi (pi/space_in.h) and in the
 * simulator (nav/build_wasm.sh). No C library, no memory of its own but this struct.
 *
 * The map: layers of NEAR_N by NEAR_N cells, in the drone's own frame (0, 0, 0 where it lifted off; x ahead and y left as
 * it faced then; z up). A cell is unseen, free, solid, or likely free (nobody looked at it, but what is under it is free).
 * Each layer comes by itself, so one that is lost on the way is one layer older, no more; without the base the last map
 * stays, and says how old it is.
 *
 * Lines (after "space "):
 *   map CELL K OX OY DATA     layer K (its cells are K × CELL to (K + 1) × CELL high), CELL [cm] wide cells, the first at
 *                             OX, OY [cells]. DATA: runs, one or two of [A-Za-z0-9-_] each: the first's 6 bits: 2 the
 *                             cell, 4 how many less one; 15: the next one's 6 bits more. Rows along x, y after y. What it
 *                             leaves out at the end is unseen
 *   body R H IX IY IZ IH LOOK the drone: how far from its middle nothing may be [m], half its height with that [m], and which
 *                             of its program's show values are its x, y, z [m] and its heading [deg, + right]. LOOK
 *                             (may be left out): which way its cameras look, level: a bit for each of NEAR_DIRS directions,
 *                             1 ahead, 2 the next to the left ... (1: one camera, ahead; 257: one behind too). 0: none does:
 *                             it finds its way only where it was seen free, which is where it has been
 *   goal X Y | goal none      where it is to go [m]. Said again and again: one not heard for NEAR_GOAL is given up, for whoever
 *                             gave it may be gone, and coming back it must not send the drone off by itself
 *   off                       no more of it: the map is gone
 */
#ifndef NEAR_CORE_H
#define NEAR_CORE_H
#include <stdint.h>

#define NEAR_N 48                /* cells across */
#define NEAR_L 24                /* layers kept */
#define NEAR_DIRS 16             /* directions, the first ahead, on to the left */
#define NEAR_FAR 4.0f            /* [m] as far as it looks */
#define NEAR_GOAL 3.0            /* [s] a goal holds for so long without being said again */
enum { NEAR_UNSEEN, NEAR_FREE, NEAR_SOLID, NEAR_LIKELY };

typedef struct { int k, ox, oy, have; double t; uint8_t c[NEAR_N * NEAR_N]; } near_layer;
typedef struct {
  float cell; near_layer L[NEAR_L]; double t; uint32_t lines, bad;      /* t: the last line's */
  float r, h; int show[4], look;
  float gx, gy; int goal; double goal_t;
  /* the slice it flies in, worked out when the map, its place in it or the goal changed */
  int ox, oy, k0, k1, dirty, planned; double plan_t; float px, py;
  uint8_t flat[NEAR_N * NEAR_N]; float d[NEAR_N * NEAR_N];              /* what is at its height; how far each cell is from anything solid [m] */
  float cost[NEAR_N * NEAR_N]; int16_t from[NEAR_N * NEAR_N], heap[NEAR_N * NEAR_N * 2]; int heaps;
  int way; float wx, wy, left;
} near_map;

/* have: a map is there. free, solid: how far it can go in each direction until something solid or unseen is as near as it
 * may be, and until something solid is [m]; the first ahead, on to the left. nearest: the nearest solid thing at its height, from its
 * middle [m] (NEAR_FAR: none), nf, nl: which way that is. way: 0 no goal, 1 on its way, 2 there, 3 as near as it gets, 4 at the
 * edge of what has been seen, and the way goes on there. f, l: the direction to go now (3: where the goal is, 4: where to look); left: how far it is still [m]. body, look: the line's R and LOOK. */
typedef struct { int have; float age, free[NEAR_DIRS], solid[NEAR_DIRS], nearest, nf, nl, body; int way; float f, l, left, look; } near_out;
#define NEAR_FLOATS 42           /* as the program gets it (s.near, fc/rt_core.h RT_PI_S_NEAR): in this order, without `have` */

void near_init(near_map *M);
/* A line, without its "space ": 1 taken, 0 not one of these, −1 one of these but wrong. */
int near_line(near_map *M, const char *s, double t);
/* At x, y, z [m], turned so that ahead is (c, s): the answers. */
void near_step(near_map *M, float x, float y, float z, float c, float s, double t, near_out *O);
void near_floats(const near_out *O, float *o);
#endif
