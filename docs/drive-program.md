# The driving program

`defaults/programs/drive.json` drives a robot on wheels. A design with driven wheels and no propeller starts with it, as one with
propellers starts with the [flight program](flight-program.md). It runs on the ESP32 alone, 1000 times a second; there is no part
on a Pi. The shipped **Rover** (`defaults/layouts/rover.json`) runs it: two 60 mm wheels on N20 gear motors with encoders, a swivel
caster, an ESP32 with an MPU-6050, two DRV8838 bridges and a 2S pack.

Nothing in it is written for that rover. LiftLab works out from the design what each output turns and how that carries the robot, and
puts it in the program's constants (`wheel.…` in the panel's `design`, [below](#what-it-gets-from-the-design)). The same program
drives four wheels (it skids round), omni and mecanum wheels (it goes sideways too), and wheels on every joint motor that can turn
on and on: `gearmotor`, `servo360`, `sts3215`, `dynamixel-x`, `damiao`, `robstride`, told a speed or a torque.

## Driving it

| | |
|---|---|
| **Arm** | The motors may turn. It refuses, and says why, before Run, on its side, or with no driven wheel |
| W S or ↑ ↓, A D or ← → | Ahead and back, turning. Let go, it stops and stands. With wheels that go sideways: ← → sideways |
| **Stop here** (Space) | Ends a move, stands |
| **Home** (H) | Back to where it started, facing as it did |
| **Forward**, **Turn**, **Sideways** (Control) | One move each press, as far and as fast as the sliders beside them say |

**What it says it does:** Disarmed, Standing, Driving, On its way, Stuck, No link.

## How it works

One function a file; `tick` calls them in this order.

| | |
|---|---|
| `attitude` | Which way is up, from the gyro and the accelerometer. Standing still, it learns the gyro's offset: each reading counts by how sure it is of the offset already and by what shakes it. It keeps how far off the gyro may be (`gyroOff`) |
| `wheels` | How far each wheel turned, from its encoder or its motor's own word. With neither, from what it was told |
| `place` | Its heading and its place. The gyro and the wheels both say how fast it turns, and each counts by how sure it is; when they differ, the wheels slip, and count less. A slope is taken into account |
| `arming`, `halt` | Arm, and what stops it all: fallen over, a wheel that turns against its command |
| `asked` | The sticks, the moves, home, the lost link: the speeds asked for |
| `drive`, `wheelAsk`, `push` | The heading it keeps, how fast each wheel should turn, and what its motor is sent for that. It keeps what a slope takes when it stands |
| `motorTest` | The motor test of the Status tab |

**It holds its heading** against a knock, also straight on under a stick. Standing, turned by hand past `handTurn` (0.1 rad), it
stays the way it was turned.

**When the link is lost** it stops by itself 0.3 s later (`linkLost`) and holds its place, on a slope too. The page back, it drives on. The
panel's `cover` says so to the runtime, which would otherwise let its motors go after 0.5 s. After 2 minutes the
runtime stops it all the same, until Run ([Panic](fc-runtime.md#panic)).

**Stuck**: a wheel pushed hard for 1 s that doesn't turn. It stops pushing and says which wheel. **A wheel that turns the wrong
way** (an encoder's A and B swapped) would run away: it disarms and says which. **Battery low** (the design's low limit for 3 s):
it goes on at 0.4 of the speed.

## What it gets from the design

A list constant has a number for each output, in the wiring's order.

| Key | |
|---|---|
| `wheel.kind` | What it turns: 0 no wheel; told 1 how much of its power, 2 a speed its motor holds, 3 a torque |
| `wheel.top`, `wheel.full` | How fast it turns at most [rad/s], and what it is sent for that |
| `wheel.start`, `wheel.quick` | How much of that it needs to begin to turn, how fast it speeds up |
| `wheel.step` | What one count of its encoder turns it [rad] |
| `wheel.ahead`, `wheel.left`, `wheel.turn` | How fast it turns for 1 m/s ahead, 1 m/s to the left, 1 rad/s to the left |
| `wheel.wayAhead`, `wheel.wayLeft`, `wheel.wayTurn` | The other way round: how far each radian of it carries the robot |
| `wheel.about` | How far ahead of the robot's middle the place is that it turns about [mm]. The place it shows is its middle's |

The wheels' real size is a little off the design's: have it go 1 m, measure how far it went, and make that its `tyre` (0.98 for 98 cm).

## How good it is

The shipped rover in the simulator, which has the tyres' creep, the sensors' noise and the gyro's offset in it (`tools/test_rover.js`):

| | |
|---|---|
| How fast, how steep | 0.95 m/s and 877°/s at most; slopes up to 24°, then its wheels slip |
| A square: ahead 1 m, right 90°, four times | ends 1 cm from its start and 1.3° off; it reckons 1 mm and 0.7° |
| Home, from 1.8 m away | 1 cm and 0.5° off |
| Knocked round at full speed | 0.2° off its heading a second later |
| 3 m up 10° and 18° | 10 s each. Then it stands: under 0.01 mm in 6 s, armed or disarmed |
| Link lost at 0.6 m/s | stands after 0.6 s and 27 cm |

The others, one like it with each kind of motor or wheel (told a speed unless it says so), told to go 1 m and turn 90°:

| | went | turned |
|---|---|---|
| no IMU · a ball instead of the caster | 0.99 m · 0.99 m | 89° · 90° |
| an encoder of 40 counts a turn · none at all | 0.99 m · 1.13 m | 89° · 90° |
| four tyres · four mecanum wheels | 1.00 m · 1.00 m | 89° · 90° |
| `servo360` · `sts3215` · `dynamixel-x` | 0.98 m · 0.99 m · 0.99 m | 90° each |
| `damiao`, 2 kg, told a speed · a torque | 0.98 m · 0.98 m | 90° · 90° |
| `robstride`, 6 kg, told a speed · a torque | 0.97 m · 0.96 m | 90° · 90° |

A heavy robot's tyres are pressed in, so they roll a little shorter than their radius says: that is what `tyre` is for.

## What it doesn't do

- **It wasn't tried on a real board.** In the simulator, and in the ESP32's whole firmware run on a computer
  (`tools/test_flight_fw.js`): there it drives the square, keeps still on a slope and stops without its page.
- **The compass isn't used**: indoors, close to its motors, it would mislead. So its heading drifts with the gyro, slowly, and its
  place drifts with its heading.
- **Wheels that slip straight on** (against a wall) aren't noticed: the encoders count on and it believes them.
- **Disarmed on a slope** only its motors' brake and gears hold it. A motor told a torque holds nothing then: it rolls.
- **It finds no way round things.** Home is a straight line, and Go to and Navigation are the flight program's (they need its part
  on the Pi).
- **Steering by a servo** (a car): its wheels are taken to point where the design has them.

## Without a Pi

The real link ends in `dfb_pi`, on a Pi or on the computer ([On the bench, without a Pi](hardware-wiring.md#on-the-bench-without-a-pi)).
So a robot with an ESP32 alone is reached over its USB cable, or through a pair of serial radios on its link pins (`link_uart=TX,RX`,
`baud=115200` or more; not tried). The ESP32's own Wi-Fi is not a link yet.
