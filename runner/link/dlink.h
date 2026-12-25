/* The drone's link over any radio: the part that is the same whatever carries it (docs/drone-link.md).
 *
 * Two ends, the ground and the air, each with the same list of paths (one a kind: Wi-Fi, ExpressLRS, ESP-NOW…), each
 * path something that takes a packet and may lose it. What goes over them is messages, of a few types (DL_*), each
 * with its place in the queue: a full path sends Run and Stop first, the commands and the knobs before the telemetry, the
 * telemetry before the light map and the log lines, those before pictures and files. (Only the sender knows the places: the
 * other end may be older.) A message goes over the first path in the list that works; when that one stops, what it hadn't
 * delivered goes over the next.
 *
 * Some things are worth only their newest: a layer of the light map, a camera's picture. dl_put says which thing a message is
 * of: a newer one takes the place of one that still waits, and one that has begun to go is let finish. So they take what room
 * the rest leaves, however little, and what does come is new.
 *
 * A packet: a byte (what it is, whose, the path), its number, chunks, and a tag (SipHash-2-4 over it, under the binding
 * phrase's key, with both ends' session numbers in it: a recording of another session is worth nothing, and one of
 * this session's is refused by its number). The ends meet with a hello that carries the session numbers.
 *
 * A chunk: a piece of a message (type, message number, where it goes), what came (the last 33 packet numbers of one
 * path: it can come back over another, so a path that carries one way only works beside one that answers), or the
 * ground's heartbeat (which knobs are the latest, and which path it uses). Pieces that didn't arrive are sent again
 * (the sender sees the gap in the numbers), for as long as their message is worth sending (its type's life).
 *
 * State (the knobs up, the telemetry down) goes as what changed since a frame the other end is known to have: the
 * newest replaces one that hasn't started going. See dl_state.
 *
 * No files, no sockets, no clock: the caller brings packets and the time (dfb_link.c; test_dlink.c). */
#ifndef DLINK_H
#define DLINK_H
#include <stdint.h>

enum { DL_GROUND = 0, DL_AIR = 1 };
/* the kinds of path: the same numbers at both ends (a packet says which it came by) */
enum { DL_WIFI, DL_ELRS, DL_ESPNOW, DL_BLE, DL_SERIAL, DL_NRF24, DL_MQTT, DL_KINDS };
extern const char *const DL_NAME[DL_KINDS];
/* the types of message */
enum { DL_CMD = 1, DL_DATA, DL_KNOBS, DL_STATE, DL_LOG, DL_FILE, DL_TYPES };
/* the places in the queue, the first to go first: each type's own, and three that a sender gives (dl_put): what can't wait (Run and
 * Stop), the light map, pictures */
enum { DL_NOW = 1, DL_AT_CMD, DL_AT_DATA, DL_AT_KNOBS, DL_AT_STATE, DL_FRESH, DL_AT_LOG, DL_PICTURE, DL_AT_FILE, DL_PLACES };

#define DL_MTU 1200            /* [bytes] the biggest packet of any path */
#define DL_MSG 1440            /* [bytes] the biggest message (a lab datagram, lab_tap.h LAB_DGRAM, and its head) */
#define DL_MSGS 448            /* messages on their way at once (a whole program's pieces among them: lab_tap.h LAB_IMG_MAX) */
#define DL_THINGS 96           /* things of which only the newest counts: the light map's layers, the cameras, the jobs' values */
#define DL_SENT 64             /* packets of a path not yet known to have come */
#define DL_REFS 10             /* pieces a packet carries at most */
#define DL_IN 24               /* messages coming in at once */
#define DL_STREAMS 12          /* kinds of state at once */
#define DL_KEEP 16             /* frames of each kept, for the changes to refer to (to the last half of them: one that comes late finds its own still there) */
#define DL_WORDS 330           /* the longest state frame, in 32-bit words */

typedef struct {
  int mtu;                     /* its biggest packet [bytes]; 0: there is no such path */
  double rate;                 /* [bytes/s] what it carries one way */
  int tx, rx;                  /* it carries what we send; what they send */
  int polled;                  /* one way at a time: the air answers each packet of the ground's, and neither talks over the other */
  int slow;                    /* state goes rounded to what its numbers are worth, not bit for bit */
  double keep;                 /* [s] a packet at least this often */
  int (*send)(void *ctx, const uint8_t *p, int n);   /* 1: taken. 0: full now, ask again */
  void *ctx;
} dl_path_cfg;

typedef struct {
  uint32_t seq; double t; int live, n;
  struct { int16_t slot; uint16_t gen, at, len; } r[DL_REFS];   /* (in granules) */
} dl_sent;
typedef struct {
  dl_path_cfg C;
  uint32_t tx_seq; dl_sent S[DL_SENT];
  double t_tx, t_rx, t_fine, tokens, t_tok, rtt, quick, busy_until;   /* t_fine: when it last started to work; quick: the round trip when nothing holds it up */
  int fine, up;                                               /* it works; and long enough to use it */
  uint32_t rx_top; uint64_t rx_bits; int rx_any, rx_owed; double t_owed;   /* what came, and what of it we haven't said */
  uint32_t q_top, q_got; double t_q; float lq;                /* how much of theirs comes [%] */
  uint32_t a_top; float lq_out;                              /* of ours, as they say */
  int polls;                                                  /* one way at a time: the air's turns */
  float slack;                                                /* 0.25–1: of the rate, less while much is lost */
  uint32_t n_tx, n_rx, n_lost, n_bad;
} dl_path;

typedef struct {
  uint8_t *b; int n, type, pin;  /* pin: only over this path (−1: the first that works) */
  uint16_t id, gen; double t, life, t_gone; int live;
  uint8_t need[DL_MSG / 4 / 8 + 1], have[DL_MSG / 4 / 8 + 1]; int left, todo;   /* granules to send; those that came; how many haven't; how many to send */
  int stream; uint8_t sid; uint32_t hash;
  uint8_t place, next; uint32_t what; double since;   /* what: which thing it is of (0: none); next: its turn hasn't come; since: its thing waits since */
} dl_msg;
/* a thing of which only the newest counts. n: its messages that go, and that wait; last: the newest's number; begun: that one goes; full: there was no room for it */
typedef struct { uint32_t what, last; int n[2], any, begun, full; double since; } dl_thing;
typedef struct { int type; uint16_t id; int used, n; double t; uint8_t got[DL_MSG / 4 / 8 + 1]; uint8_t b[DL_MSG]; } dl_in;
typedef struct { uint8_t sid; int n, ok; uint8_t b[DL_WORDS * 4]; } dl_frame;
typedef struct {
  int key, nums;                 /* what it is (the record's type); −1: free. Its words are floats */
  dl_frame F[DL_KEEP];           /* the last frames, as the other end has them */
  uint8_t sid; int base;         /* ours: the last one's number; the newest the other end surely has (−1: none) */
  uint8_t wait[DL_WORDS * 4 + 8]; int wait_n, going; double wait_t;   /* the newest, until the one before has gone */
  uint8_t rx_sid; int rx_any;
} dl_stream;

typedef struct dlink {
  int role; uint64_t k0, k1; uint32_t me, peer, cand; double t_peer, t_hello; int answer;
  dl_path P[DL_KINDS]; int order[DL_KINDS], n_order;
  dl_msg M[DL_MSGS]; int top; uint16_t next_id; dl_thing N[DL_THINGS];   /* (top: none beyond it) */
  dl_in I[DL_IN]; struct { uint16_t id; uint8_t type; } done[512]; int done_n;
  dl_stream Tx[DL_STREAMS], Rx[DL_STREAMS];
  int want;                      /* the air: the path the ground uses */
  /* the heartbeat. The ground: someone's knobs are live until; the air: when it last heard that, and which */
  double alive_until; uint8_t beat_sid; double t_beat, t_count; uint8_t count; int beat_last;
  /* a whole message (DL_STATE and DL_KNOBS: key and the frame) */
  void (*take)(void *ctx, int type, int key, const uint8_t *b, int n);
  void *ctx;
  uint32_t n_dropped;
} dlink;

uint64_t dl_siphash(uint64_t k0, uint64_t k1, const uint8_t *m, int n);
/* session: a random number of this start's own. order: the kinds, the first to use first. */
void dl_init(dlink *D, int role, const char *phrase, uint32_t session);
void dl_path_set(dlink *D, int kind, const dl_path_cfg *C);   /* (added after those set before) */
void dl_close(dlink *D);
/* A packet that came by this path: 1, theirs and new; 0 dropped. */
int dl_rx(dlink *D, int kind, const uint8_t *p, int n, double t);
#define DL_NUMS 256            /* with a state's key: its words are floats (a slow path rounds their changes) */
/* A message to send: 1 queued. key: which state it is (DL_STATE, DL_KNOBS), else 0. A message like one still waiting isn't queued twice. */
int dl_send(dlink *D, int type, int key, const uint8_t *b, int n, double t);
/* One at another place in the queue (not DL_STATE nor DL_KNOBS). what (0: nothing of the kind): the thing it is of, if only the newest of
 * it counts; number: which one of it this is, the same for all the messages it takes. 0: no room for it (then for none of it). */
int dl_put(dlink *D, int type, int place, uint32_t what, uint32_t number, const uint8_t *b, int n, double t);
/* What still waits at this place, or hasn't come, isn't sent any more; and what there is of a thing. */
void dl_forget(dlink *D, int place);
void dl_forget_of(dlink *D, uint32_t what);
/* Every few ms: what's due goes out. */
void dl_poll(dlink *D, double t);
/* Works now: the other end's packets come (and ours arrive, where they can say). */
int dl_up(const dlink *D, int kind, double t);
int dl_use(const dlink *D, double t);                          /* the path in use, −1 none */
/* The air: the ground's pilot is there, and its latest knobs are the ones we have. */
int dl_alive(const dlink *D, double t);
/* A path whose radio has a channel of its own for the heartbeat (ExpressLRS's sticks): four bytes to send there as
 * often as they go (0: no one flies now), and those that came. lq: what the radio itself says [%] (−1: it doesn't). */
int dl_beat_out(dlink *D, int kind, uint8_t b[4], double t);
int dl_beat_in(dlink *D, int kind, const uint8_t b[4], double t);
void dl_lq(dlink *D, int kind, int lq);
#endif
