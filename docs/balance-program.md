# The balancing program

`defaults/programs/balance.json` keeps a robot up on two wheeled legs. It runs on the ESP32 alone, 1000 times a second. The shipped
**Strider** (`defaults/layouts/strider.json`) starts with it: two legs with a hip, a knee and a 150 mm wheel each, all six on
Damiao DM-J4310 motors on one CAN bus, carbon tubes for bones, an ESP32-S3 with an IMU, a 6S pack. It weighs 2.6 kg.

## Driving it

| | |
|---|---|
| **Arm** | It gets up from its feet once it has lain still for a moment. Off: it sits down, then lets its motors go |
| W S or ↑ ↓, A D or ← → | Ahead and back, turning |
| **Hop**, **Show** (on the 3D view) | A hop, standing or driving; half a minute of what it can do |
| **Stop here** (Space), **Home** (H) | Ends a move or the show and stands; back to where it started |
| **Height** (Control) | How high its hips are over its axles: 9 to 26 cm |
| **Forward**, **Turn** (Control) | One move each press |

**What it says it does:** Disarmed, Getting up, Standing, Driving, On its way, The show, Hop, Sitting down, No link.

## How it works

One function a file; `tick` calls them in this order.

| | |
|---|---|
| `attitude` | How it leans, from the gyro and the accelerometer, less what its own speeding up does to that. Lying still it learns the gyro's offset |
| `pose` | From its motors' angles: where its weight is over its wheels, how hard it is to tip, how far and how fast it rolled |
| `arming`, `asked`, `showAct` | Arm; the sticks, the moves, the lost link; the show's acts |
| `stance` | How its legs bend: its height, one leg longer on a slope or into a turn, the hop. The wheels stay under its weight |
| `balance` | The wheels' torque. It is a pendulum on wheels: the gains are worked out at every step from its weight and how its legs are bent, so it is as steady low as tall, by two sliders: how quickly it catches itself, how quickly it returns to its place |
| `motorTest` | The motor test of the Status tab |

**It finds out how to stand.** A load on its head, a slope: it leans until it no longer rolls away.

**When the link is lost** it stops and goes on standing. Letting its motors go would drop it. After 2 minutes the runtime stops it
all the same ([Panic](fc-runtime.md#panic)).

## What it gets from the design

Besides the wheels' ([the driving program](drive-program.md#what-it-gets-from-the-design)), for any design with two alike legs of a hip, a
knee and a driven wheel:

| Key | |
|---|---|
| `leg.outs` | Its outputs: hip, knee, wheel, left then right |
| `leg.bones` | How long a thigh and a shin are [m], and how far they are bent in the design [°] |
| `leg.body` | What its hips carry [kg], where its weight is ahead of and above them [m], how hard it is to tip [kg·m²] |
| `leg.weights` | A knee, an axle with its wheel [kg], what turns with the axle [kg·m²] |

A battery moved or a longer leg needs no tuning: the program gets the new numbers.

## How good it is

In the simulator (`tools/test_strider.js`):

| | |
|---|---|
| How fast, how steep | 1.6 m/s at most; up 15° and standing there |
| Standing for 20 s | within 8 cm |
| Pushed 1 m/s | leans 44°, comes back to within 12 cm |
| A step up, a bump under one wheel | 2 cm, 1.5 cm |
| Hops | standing, and at full stick both ways |
| 300 g put on its head | goes on standing |

Its own firmware on a computer (`tools/test_flight_fw.js`), with six motors that only hear and answer over the CAN bus: it stands up,
goes 1.5 m, is pushed, loses its page and sits down. All motors answered every time and the loop was never late.

## What it doesn't do

- **It wasn't tried on a real board**, and no such robot was built: the masses of its frame and head are estimates, and the hop has
  run in the simulator only. First on a real one: hung from a rope, each motor's way with the motor test, then Arm with low **Height**.
- **It doesn't get up after a fall.** It lets its motors go; put it on its feet.
- **A hop on a slippery floor** (grip under about 0.5) makes it fall. Driving there works.
- **A leg motor that stops answering** makes it fall.
- **A classic ESP32 may not have the room**: the program is 6413 words of steps, and that takes the largest size
  ([sizes](fc-runtime.md)). An ESP32-S3 has it.
