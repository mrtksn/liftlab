# Flying by commands

`defaults/programs/position-hold-pi.json` flies by commands as well as holding its place. There are three channels, and
each runs independently of the others:

| channel | command | what it does |
|---|---|---|
| turn | **Turn** with `turnDeg` (+ right) and `turnSpeed` (0–1) | turns that far at `turnSpeed` × `turnRate` (60°/s), then holds that heading |
| forward/back | **Forward** with `fwdSpeed` (−1 to 1, − back) and `moveTime` (s) | moves along its nose at `fwdSpeed` × `moveSpeed` (0.5 m/s) for that long, then holds there |
| sideways | **Sideways** with `sideSpeed` (+ right) and `moveTime` | the same, to its right |

How the channels combine:
- **Replace.** A new command on a channel replaces what that channel was doing; the others carry on. A turn is
  measured from where the turn has got to, not from where the last one would have ended.
- **Cancel one channel.** A command of 0 (Turn with 0°, or Forward with speed 0) ends that channel there.
- **Stop** ends all three. It holds where it is, facing where it had turned to.
- **Arcs.** Moves are along the drone's own axes as they turn. Forward and a turn together fly an arc. End the forward
  move mid-turn and it stops while the turn goes on.

## How to use it

1. Start hover, then throttle up to a hover.
2. Turning works from there; it needs only the gyro.
3. Moving needs position hold, holding (`holdState` 2). If it isn't holding, a move turns it on and starts once it
   holds, after a second of good flow. If it can't hold within `moveWait` (3 s), the console says why, for example
   "move refused: no position hold after 3 s. Flow quality 0.05 (needs 0.2), range 0.62 m (needs 0.25; 0: no
   rangefinder), -1: no camera". If the camera loses the floor mid-move, the move ends ("move ended: position hold
   lost") and it doesn't resume when tracking comes back.

The Pi's panel shows:
- `heading`: degrees, + right, since Start hover;
- `headingGoal`: the heading it is turning to;
- `moveFwd`, `moveRight`: how fast the hold point is moving, in m/s.

## How it works

- **Turning.** The ESP32 holds the heading in the knob `yawGoal`, which the Pi's `flyCommands` sets.
  - The heading is the gyro summed from Start hover; no compass is needed.
  - The Pi walks the goal to the target at the turn's speed. It sends the goal ahead by rate / `headingP`, so the
    flight controller turns at that rate rather than lagging behind.
  - While turning, the goal never runs more than `yawLead` (0.5 rad) ahead of the drone.
  - While not turning, the goal stays put, so a knock is turned all the way back.
  - If the Pi's program stops, `yawGoal` goes back to 0, and the ESP32 turns back to the heading it started on.
- **Moving.**
  - The position hold already keeps the drone's offset from its hold point in its own axes, turning them as it
    yaws.
  - A move slides the hold point along those axes at the commanded speed. The speed ramps at `moveAccel` (0.5 m/s²).
  - The position loop flies to the point, with the point's speed as feed-forward.
  - At the end of a move the point stops, and the drone settles on it in about a second.

## Constants

| constant | default | meaning |
|---|---|---|
| `turnRate` | 60 °/s | the turn at `turnSpeed` 1 |
| `yawLead` | 0.5 rad | how far the heading goal may run ahead of the drone while turning |
| `moveSpeed` | 0.5 m/s | the move at speed 1 |
| `moveAccel` | 0.5 m/s² | how fast a move's speed changes |
| `moveWait` | 3 s | how long a move waits for position hold to start |
| `headingP`, `maxYawRate`, `yawP`, `yawI`, `maxYaw` | 2, 1.5 rad/s, 0.3, 0.5, 0.15 | the ESP32's heading and yaw-rate loop |

## Bench results (`tools/test_fly_commands.js`)

| command | result |
|---|---|
| turn 90° right at 0.5 | 46° after 1.5 s, 90.1° at the end, at most 2.5° past it; stayed within 8 cm |
| forward at 0.4 for 2.1 s | 42 cm (42 asked), then held within 1 cm |
| sideways at 0.4 for 2 s | 40 cm |
| forward with a 90° turn on the way | an arc: 57 cm on and 57 cm right, then straight on to the right |
| forward ended mid-turn | stopped (6 cm after), and the turn went on to 180° |
| a turn of 0 mid-turn | stopped where it was |
| Stop | held, moving 2 cm and turning 0.2° after |
| floor lost mid-move | the move ended and it levelled |

## Limits

- **Knobs.** The panel has 32 knobs. A firmware from 2026-12-05 on takes 64 (docs/fc-runtime.md, "Knobs and shown
  values"); an older one takes 32, so this panel still fits it.
- **ESP32 size.** The ESP32's side is 3065 words, so it still fits an older firmware's 3072.
- **No height.** There are no height commands: the throttle is still the pilot's.
- **Moves need flow.** Moves need the camera's flow, which works at about 0.5–0.7 m up in the room it was tried in.
