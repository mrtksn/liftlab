/* What the link program makes of its settings (link_cfg.h), and the room it reckons each radio has (dfb_link.c path_of), for
 * tools/test_radios.js to hold against the radios' definitions: settings on stdin; "NAME BYTES_UP BYTES_DOWN" a link, or "! why". */
#define main dfb_link_main
#include "dfb_link.c"
#undef main
int main(void) {
  static char text[8192]; static lk_cfg C; char why_not[160]; size_t n = fread(text, 1, sizeof text - 1, stdin); text[n] = 0;
  if (lk_parse(&C, text, why_not, sizeof why_not)) { printf("! %s\n", why_not); return 0; }
  for (int i = 0; i < C.n; i++) {
    carrier c = { 0 }; c.L = C.L[i]; c.kind = c.L.kind; role = DL_GROUND; const double up = path_of(&c).rate; role = DL_AIR;
    printf("%s %.12g %.12g\n", DL_NAME[c.kind], up, path_of(&c).rate);
  }
  return 0;
}
