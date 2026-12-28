# The balancing program

`defaults/programs/balance.json` keeps a robot up on two wheeled legs. It runs on the ESP32 alone, 1000 times a second. The shipped
**Strider** (`defaults/layouts/strider.json`) starts with it: two legs with a hip and a knee on
Damiao DM-J4310 motors and a 200 mm wheel on a faster DM-S3519, all six on one CAN bus, carbon tubes for bones, an ESP32-S3 with an
IMU, a 6S pack. It weighs 2.85 kg.

## Driving it

| | |
|---|---|
| **Arm** | It gets up from its feet once it has lain still for a moment. Off: it stops, sits down, then lets its motors go |
| W S or ↑ ↓, A D or ← → | Ahead and back, turning |
| **Gentle**, **Normal**, **Sport** | How far the keys go: 1.8, 3.1, 3.6 m/s |
| **Get up after a fall** (Control, on) | Knocked over it gets up by itself. Off, it lets its motors go and stays down |
| **Hop**, **Show** (on the 3D view) | A hop, standing or driving; half a minute of what it can do |
| **Stop here** (Space), **Home** (H) | Ends a move or the show and stands; back to where it started |
| **Height** (Control) | How high its hips are over its axles: 9 to 26 cm. Going fast it stands at 20 at least, to have room to lean |
| **Forward**, **Turn** (Control) | One move each press |

**What it says it does:** Disarmed, Getting up, Standing, Driving, On its way, The show, Hop, Sitting down, No link.

## How it works

One function a file; `tick` calls them in this order.

| | |
|---|---|
| `attitude` | How it leans, from the gyro and the accelerometer, less what its own speeding up does to that. Lying still it learns the gyro's offset |
| `pose` | From its motors' angles: where its weight is over its wheels, how hard it is to tip, how far and how fast it rolled. When its wheels disagree, one slips or is off the ground: it goes by the one that carries its weight |
| `arming`, `asked`, `showAct` | Arm; the sticks, the moves, the lost link; the show's acts |
| `stance` | How its legs bend: its height, one leg longer on a slope or into a turn, the hop. The wheels stay under its weight. Speeding up its legs get longer, so its hips stay nearly as high |
| `balance` | The wheels' torque. To speed up it leans first, no harder than it can hold. It turns no harder than it leans for. Staying up gets the torque first, turning what is left, and a wheel that spins is held back. It is a pendulum on wheels: the gains are worked out at every step from its weight and how its legs are bent, so it is as steady low as tall, by two sliders: how quickly it catches itself, how quickly it returns to its place |
| `motorTest` | The motor test of the Status tab |

**Fallen over, it gets up** (`arming`, `stance`, `balance`; the settings are in Tuning → Getting up):

1. Its wheels stop, its legs fold and swing right round, over its top, until its wheels are nearly under its weight.
2. Its wheels kick it up. If that isn't enough its legs go on to the next try.
3. It balances, its body still any way up, then turns that upright on its legs and stands.

While it lies there it trusts the accelerometer ten times more: after a tumble the gyro can be 50° out. How fast it tips it takes from the
gyro and its hip motors, else its body's turning would look like falling. **Arm** off lets go at once, and Arm works while it lies there. After
30 s without getting up it lets go and says so.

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
| How fast | 3.6 m/s; 0 to 3 m/s in 1.2 s; stops from full speed in 1.3 s, 2.7 m |
| Turning | 270°/s on the spot; at 2.8 m/s it leans 20° into the curve |
| How steep | up 15° and standing there |
| Standing for 20 s | within 7 cm |
| Pushed 1 m/s | leans 50°, comes back to within 2 cm |
| Keys pressed any which way, hops too | no fall in 2 minutes at its usual height; crouched, one, and it got up |
| Knocked over | 84 random crashes, on open ground, between walls and on a slippery floor: 82 threw it over and it got up from each, mostly in 3 to 5 s, at most in 11 |
| A step up, a bump under one wheel | 2 cm, 1.5 cm |
| Hops | 6 cm, standing and at full speed. Its leg motors aren't fast enough for more |
| 300 g put on its head | goes on standing |

Its own firmware on a computer (`tools/test_flight_fw.js`), with six motors that only hear and answer over the CAN bus: it stands up,
goes 1.5 m, is pushed, loses its page and sits down. All motors answered every time and the loop was never late.

## The wheel motors

The DM-S3519's speed, torque, size and weight are from Damiao's manual. The ranges its messages are scaled by aren't in it, so the design takes 12.5 rad, 50 rad/s and 10 N·m: set the motor to the same with Damiao's tool, or what it does and what it is
told won't match.

## What it doesn't do

- **It wasn't tried on a real board**, and no such robot was built: the masses of its frame and head are estimates, and the hop has
  run in the simulator only. First on a real one: hung from a rope, each motor's way with the motor test, then Arm with low **Height**.
- **Getting up needs hips that turn 500° each way.** On a real robot the cables to its knees and wheels must allow that. If they don't, switch
  **Get up after a fall** off.
- **Crashes don't break anything** in the simulator. A real one at full speed would.
- **A slippery floor** (grip under about 0.5): setting off at full speed makes it fall, and so can a hop. With **speeding up** at 1.2 m/s² it
  drives there.
- **Running into something** at speed makes it fall. So does a 12 mm bump under one wheel, sometimes, at full speed.
- **A leg motor that stops answering** makes it fall.
- **A classic ESP32 may not have the room**: the program is 7946 words of steps, and that takes the largest size
  ([sizes](fc-runtime.md)). An ESP32-S3 has it, with firmware from 28 December 2026 on.
