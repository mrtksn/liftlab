# The flight program

`defaults/programs/flight-pi.json` flies the drone from LiftLab's controls. The Pi flies the flight; the ESP32 keeps
the drone level and safe.

Load in the FC lab lists it as *Flight program, self-tuning*. *Flight program* (`flight-pi-hand.json`) is the one before
it, as flown on 16 December 2026: its filters are sliders you set, and it stays as it is.

Its Pi side (`pi`, at 100 Hz) does these:
- arms the motors, one after another or together, and runs the motor test (`flightPi`)
- lifts off to a set height, on the accelerometer until the ToF can read, holds that height, and lands (`climb`)
- keeps the space around it: where it is, how high, and the floor's shape (`space`, [below](#the-space-around-it))
- holds the drone's place on the camera's flow
- moves it by the sticks and by commands ([fly-commands.md](fly-commands.md))
- tunes its gains ([autotune.md](autotune.md))
- watches for oscillation and turns the gains down while it lasts

Its ESP32 side (`tick`, at 1 kHz) does these:
- the attitude, the calibration, and the height estimate (accelerometer, ToF, barometer)
- the level loop and the heading, at the collective the Pi asks for
- the heading: the gyro summed, its drift pulled out by a compass when the design has one (`compassGain`). The
  compass pulls by how much it is to be believed, on its own readings, whatever the camera sees, so it holds the
  heading at lift-off too: not at all once the field's size or slant has moved from the start, or it disagrees with
  the gyro by more than drift could (`compassFar`). It also learns the gyro's yaw bias as it warms up.
- the gyro's offset, learnt at rest with the motors off: its mean over the last `biasFor` seconds.
  Arming's first second (`escArm`) still counts as rest: armed the moment it starts, it would otherwise fly on what the
  gyro read while it settled on its feet, and its level would drift. Hanging on a rope the
  drone turns slowly, and the gyro alone can't tell that from an offset (the real one learnt 1.3°/s so, and its heading
  was 34° off after 26 s). The compass can: what it turned meanwhile is taken back. Indoors it wanders about 2° itself,
  so leave the drone 20 s at rest before arming.
- auto-tune's relays: they push the drone and measure its swings at 1 kHz. The Pi sees the gyro only 100 times a
  second, too few to time the pushes or see a swing's third harmonic, which the model needs.
- safety: it stops the motors on its own (below), and lands by itself if the Pi goes quiet in flight

It grew from `position-hold-pi.json`, and keeps its attitude loop, commands and auto-tune.

Load it in the FC lab (**Open**, or paste it), then **Save changes to the design**. On the real drone, **Send** it
(that saves it to the design too), then **Run**.

## The controls

The drone card and the flight keys reach the program. These panel knobs carry a `pilot` role or a `stick`
([fc-runtime.md](fc-runtime.md)):

| LiftLab | the program's knob | what it does |
|---|---|---|
| drone card **Arm** | `arm` (switch) | starts the selected sequence. Off stops all motors immediately in any phase (the ESP32 does that itself) |
| **Sequential arming** | `sequential` (switch, defaults on) | On starts outputs 1 through 4 in order. Off starts all four together. Arm samples this setting once per attempt |
| drone card **Take off / Land** | `fly` (switch) | on: lifts off to `liftHeight`. Off: lands, then idles |
| **Hold** (Space), the card's Hold | `stop` (button) | ends any command and holds where it is |
| W / S (Climb, Descend) | `climb` (stick) | a climb rate, up to the slider `stickClimb` (2 m/s) at full stick; the height stays where it comes to rest. Between the [limits](#the-limits) `floorMin` and `floorMax`, slowing near either; it says when it is at one |
| the move keys and pad | `roll`, `pitch` (sticks) | while the Pi holds its place: move the hold point at up to the slider `stickSpeed` (4 m/s), and the drone goes after it, leaning up to the slider `stickTilt` (30°), as hard as the slider `agility` says; let go, it brakes and holds there. Otherwise they lean it, up to `stickLean` (14°) and `stickTilt` |
| the turn keys and pad | `yaw` (stick) | turns it, up to the slider `stickTurn` (90°/s), then holds the new heading |

Gentle, Normal and Sport scale how far the keys move the sticks (35 %, 65 %, all).

**How strong the sticks are** is five sliders in the Tuning tab, read all the time: move one in flight, even with a key held, and
it applies at once.

| slider | from to | by default | at Normal |
|---|---|---|---|
| **agility** `agility` | 0.5 to 6 | 4 | how hard it goes after the spot, and brakes: 1 soft (leans 16°), 6 sharp |
| **stick speed** `stickSpeed` | 0.2 to 8 m/s | 4 | 2.5 m/s |
| **stick lean limit** `stickTilt` | 5 to 45° | 30 | 30° (a limit, not scaled): the most it leans for that |
| **stick climb** `stickClimb` | 0.2 to 3 m/s | 2 | 1.3 m/s |
| **stick turn** `stickTurn` | 20 to 180°/s | 90 | 58°/s |

They start from the panel's `value` each time the page opens. The **Save** beside each one (Tuning and Control tabs, and the FC lab's Panel card) makes where it stands the value it starts from; ✓ Saved says it is there already.
Anything else that flies it (a handset with real sticks) sets the same knobs: `roll`, `pitch`, `yaw` and `climb`, from −1
to 1, as far as the stick is pushed, and these five. A stick counts from its dead middle (`stickDead`), so a little of it is slow whatever the full speed is.

**Still tame?** Soft level gains no longer slow it: a lean asked for is pushed at once ([below](#staying-level)). Raise
`agility`, then `stickTilt`. A hover that needs most of the throttle has little left to lean with: that is weight or the pack.

The faster it moves, the harder the floor is for the camera to follow: raise `stickSpeed` a step at a time. With tracking
lost (`holdState` 3) the sticks lean it, nothing limits its speed, and let go it levels but coasts until the camera has the floor again.

On the Manual throttle the climb keys do nothing: the throttle slider flies it.

The flight controls (Arm, Take off, the throttle, the moves, calibration, the motor test) are in the **Control** tab on
the right. What you tune is in the **Tuning** tab on the left, by what it is for, with every constant and what it does:
- **gyro low-pass, D low-pass, notch**: the [filters](#filters)
- **lift-off height** `liftHeight`: 0.6 to 2 m above the floor, 0.8 by default. Moved in flight, the drone goes there. Started in
  the air (hanging on a rope), it is still above the floor, but at least 10 cm over where it started
- **never closer to the floor** `floorMin` (0.7 m) and **never further above the floor** `floorMax` (1.5 m): the [limits](#the-limits)
- **lift-off throttle rate** `liftRate`: how fast the throttle rises while it waits to leave the ground, from 0.05 to 1 a second, 0.3 by default
- **P, I, D**: the level
- **hold P, hold I, hold D**: the place ([below](#holding-its-place))
- **Oscillation guard**: a switch, on by default. Stop leaves it as it is
- **Manual throttle** with its slider: for tests on a rope. From idle, the slider is the collective and the level is held.
  On the floor the level has no I terms: the floor holds the drone, so they would only wind up, then tip it as it gets
  light (the real drone pitched forward that way on 2026-12-12). They come on once it is off the ground: it rose
  (`liftH`, `liftV`, as in lift-off), or the throttle is past `manualLift` (90 %) of the hover throttle it knows (it
  learns one each time manual lifts it, and on every take-off). Under `manualFly` they go again

## Filters

The motors shake the gyro, and the level answers what it reads: without filters the motors chase their own shaking. Each
filter also makes the answer later, and a late answer wobbles. So filter as little as the drone needs.

| slider (Tuning → Filters) | from to | by default | what it does |
|---|---|---|---|
| **gyro low-pass** `gyroHz` | 40 to 160 Hz (160: off) | 80 | softens everything faster than this, twice in a row |
| **D low-pass** `dHz` | 30 to 160 Hz (160: off) | 160 | once more, for D only: D feels the shaking most |
| **notch follows the motors** `notchFollow` | off, on | off | a notch that stays on the motors' shaking by itself, as they speed up and slow down |
| **notch, not following** `notchHz` | 50 to 400 Hz (0: off) | 0 | a notch that stays at one frequency. Not used while the other follows |
| **notch width** `notchWide` | 10 to 100 Hz | 50 | how much around it. Wider follows a motor whose speed changes, and is later |

**Tune filters in flight** (`autoFilter`, on by default) sets them for you, all the time it flies; the sliders it took over
turn grey. Off, the sliders fly, in flight too. It measures, for roll and pitch (`steadyAxis`):
- **Noise**: how much the gyro shakes, raw and after the filters. The 4th difference of samples 10 ms apart leaves the flying out
- **Answers in**: how long from a push of the motors to the turn, and how strongly it turns, from plain flying, with how sure that is (±, two
  standard errors). It goes by it once that is under 40 % (`answerSure`), and keeps it for the next flight

A lower low-pass lets less shaking through but answers later. So it takes the low-pass, from `steadyLow` to `steadyHigh` (40 to 150 Hz), where the two
cost least (`steady`): the noise may shake the motors by 1 % of the throttle (`shakeOk`), and gain times lag may be 0.9 (`loopOk`; at 1.57 it
swings by itself). Gains too high even there come down, an axis' P, I and D together, to what the lag allows, and go up again when it answers sooner: that is **Gains ×**.
The notch follows the motors meanwhile. While auto-tune swings the drone it waits. A knob the Pi sets brings the low-pass, `filterHz` (0: the sliders).

On the flight of 2026-12-16 17:22, which wobbled at 5 Hz, it would have known pitch's answer to ±22 % as the drone left the floor (46 ms), and flown
0.6 of its gains. On the bench, a drone that late swings at 9 rad/s by hand and not at all with it.

To set them by hand, see what shakes it first. In a steady hover press **Record vibration**: the ESP32 sends 2 seconds of the raw
gyro, all 1000 samples a second, and nothing changes in the flight. The chart under the button shows how hard it shakes at
each frequency, and what the filters leave of it as you move them. When one frequency stands out (over 2 °/s), **Set the
notch to … Hz** puts the notch there, and **Follow the motors** turns on the one that stays on them. With the notch on the peak, try the gyro low-pass higher: the answer comes sooner, and
P and D can often go up. Record again after changing the propellers, the motors or the weight.

The simulator shows the same chart once its frame may vibrate (**Let the frame vibrate** under it, or **Environment → Extra physics**), with the
names of what shakes and what rings over the humps. So a stiffer arm, soft pads or a filter can be tried there first
([how close it is](simulation-physics.md#vibration-through-the-structure)).

**The notch that follows** does what Betaflight's dynamic notch does. Betaflight looks for the peaks in a spectrum, for each axis, and puts
several notches on them. This is one notch for all three axes: `followShake` tracks the strongest shaking between `notchLow` (80 Hz)
and `notchHigh` (400 Hz), at 1 kHz, and is on it within about 0.1 s. With nothing shaking it stays where it was. The Tuning tab
says where it is. Motors that spin at different speeds need a wider notch, or the low-pass takes the rest. Betaflight's other one, the RPM
filter, needs ESCs that report their speed (bidirectional DShot), which these don't. In simulation, with each motor shaking at its own
speed, the motors' jitter in climbs and moves went from 3.2 % of the throttle a loop to 0.3 with it (0.9 with a fixed notch).

The recording is 40 log lines. On a bad link some are lost; the chart uses the stretches that came whole, and says to press
again when there are too few.

Calibrate once. LiftLab's **Tuning → Calibration** does it (and puts it in the simulated drone too), or the program
by itself: disarmed and still, press **Set level** on level ground, then lift the nose 30 to 70° and press
**Set nose up**. The program logs `levelZ` and `levelX`, and LiftLab sends the program the drone runs straight back
to it with them in its constants (the console says "keeping levelZ … on the drone"). The ESP32 keeps that program in
flash, so the calibration lasts through restarts and reboots. The FC lab project gets the same constants.

When only the level is off (the IMU board shifted), **Set as leveled** in Tuning → Calibration sets it in one press
(docs/hardware-wiring.md).

It changes only when you calibrate again. **Set level** on its own changes nothing yet: the calibration it has
flies on until **Set nose up** completes the new one. A drone that was never calibrated refuses to arm with
"calibrate first" (`phase` −2 or −1).

**Arm** on the real drone runs the program first if it is loaded but not running (Ready, or halted after a panic, on
the ESP32 or the Pi), and switches on once both say they run (up to 8 s: a noisy link takes seconds). It isn't armed
while the ESP32 reads no IMU. A refusal, a program that can't run, or no answer within 3 s: the banner over the 3D
view and the console say so, and the switch goes back off. While connected, the banner also says when a program on the drone is halted,
and why (`js/drone-arm.js`).

Every command must be answered (`"ack": true`, [fc-runtime.md](fc-runtime.md)): what can't be done now is refused, with
why, on the control itself. **Take off** while it still arms is refused and goes back off; it is never remembered.

## The phases

`phase` (the Pi's) shows where it is:

| phase | | |
|---|---|---|
| 0 | disarmed | motors stopped except during Motor Test |
| 1 | arming | Hold the ESC stop pulse for `escArm` (1 s). Start at `armStart` × idle (1.2), rise to `armPeak` × idle (1.5) over `armUp` (0.3 s), return to idle over `armDown` (0.3 s), then hold idle for `armWait` (0.4 s). Completed motors stay at idle. The final wait ends arming. With these defaults that takes 5 s sequentially or 2 s together. Timing follows commanded throttle without RPM feedback. |
| 2 | idle | on the ground at `idle`, waiting for Take off. Disarms itself after `idleDisarm` (30 s; 0: never) |
| 3 | lifting off | see below |
| 4 | climbing | to `liftHeight`, at up to `liftSpeed` (0.5 m/s) |
| 5 | flying | holds its height. The sticks fly it; with none, the Pi holds its place |
| 6 | landing | down at `landSpeed` (0.35 m/s). Below `landSlowH`, or with no ToF reading, at `landSlow` (0.2 m/s). Back to 2 once it stands |
| 7 | manual | the Manual throttle switch, from 2 |
| 8 | the ESP32 brings it down | the Pi lost sight of the ESP32 in flight (no telemetry for `fcQuiet`). Back in sight, it flies on. Back to 0 once it is down |

The pulses `escStop`, `escMin` and `escMax` are the design's ESC settings (Computers → ESC configuration): changed in either place, both have them. Zero throttle sends the stop pulse, including during the initial hold and on unselected motors. Positive throttle uses the running range. The normalized motor graph displays both stop and the bottom of the running range as zero. Check the raw output pulses when diagnosing unexpected rotation.

With Arm off, the Flight tab’s **Motor Test** panel drives one selected motor or **All** at the test slider setting while held. Release the button to stop. With **Keep running** on, a press starts the motor and another stops it. The panel sends `testMotor` (0 released, 1–4 individual, 5 all) and `testThrottle`. Release the test before arming. Gyro bias learning and calibration pause during a test.

The console echoes changes to **Sequential arming** as received by the Pi. The ON or OFF message at Arm shows which mode the sequence uses. Each motor reports its requested pulse width in microseconds at start, ramp-down and idle. A disarm reports the reason and the previous phase. These messages describe commands. A stalled motor can still have a normal idle command because the program has no RPM feedback.

Each motor starts straight at a throttle above idle, not on a ramp from zero. A sensorless ESC can't reliably start a
motor on a trickle of throttle: the motor twitches and stops, a different one each time. One motor at a time also
keeps the starts from overlapping.

Arming is refused, with the reason in the console and on the banner over the 3D view (the switch goes back off), in these cases:
- not calibrated
- tilted more than `armTilt` (20°)
- moving
- Take off already on
- Manual already on
- Motor Test selected
- the ESP32 not running its program, or no telemetry from it

Panic, an output count other than the mixer's, or no IMU: the ESP32 never starts a motor and says
why ("motors stopped: …"), and the Pi disarms ("the flight controller stopped the motors").

Wait for armed idle before switching on **Take off** or **Manual**. If you switched either on during startup, turn it off and select it again after idle. Keep the other switch off. Manual checks the throttle when you select it. If the slider is above idle, lower it and switch Manual off and on again.

Returning to armed idle commands idle on all four outputs in the same step of the Pi (one knob frame), including cancelled lift-off, touchdown and leaving Manual. It never goes through a stop pulse on the way.

## The Pi and the ESP32

The Pi tells the ESP32 what to do with the motors through two knobs:
- `cmd`:
  - 0 stopped
  - 2 lifting off (level held; the I terms once it has come loose)
  - 3 flying (level held, at the collective `col`)
  - 4 plus a base-3 digit for each motor (motor 1 the lowest digit): 0 stop pulse, 1 `idle`, 2 `col`. This is
    arming, idling and the motor test. 4 is all stopped, 44 all at `col`.
  - −1: no Pi. The value it falls back to when the Pi's program isn't running.
- `col`: the collective, 0 to 1

The Pi sets 15 knobs, so any `dfb_pi` runs it (a newer one takes up to 32: [fc-runtime.md](fc-runtime.md)). Its gains go as `rollP` … `pitchD`; 0 means the sliders fly.
While auto-tune swings it (`swing` 1) no gains fly: `rollP` and `pitchP` bring the relays' pushes, `rollD` their dead band.

## What stops the motors

A drone that falls is a broken drone. So what stops the motors depends on where it is.

| | on the ground | in the air |
|---|---|---|
| Arm off, Stop (Esc), the program failing | stops | stops |
| tipped over | past `tiltAbort` (29°) for `tipTime` (0.1 s) | only lying past `downTilt` (69°) and not turning for `downFor` (1 s): it is down |
| no IMU | after `imuLost` (0.05 s) | after `imuFly` (3 s); it sinks gently meanwhile ([below](#staying-level)) |
| no Pi | after `linkLost` (0.5 s) | never: it comes down by itself, and flies on when the Pi is back |
| the page quiet | after half a second | never ([below](#when-the-page-goes-quiet)) |
| can't lift | after `liftGiveUp` (1.5 s) at full throttle, back to idle | never: it pulls on. Pulled back down to the ground, it idles after `heldDown` (5 s) |
| no height reading | never | never: it flies on the barometer |

A held Motor Test is the one exception to Arm off, and its throttle is capped at the test slider's. Stopped on the ground,
it stays stopped until the Pi has seen it and asked for 0.

Coming down by itself, the ESP32 holds it level, at `landSlow` on its own height estimate and the throttle it hovered on
(`colTau`), and stops the motors once it is down.

That the Pi's silence doesn't stop it in the air needs the runtime to know that it flies: the panel's `cover`
([fc-runtime.md](fc-runtime.md#panic)), and firmware from 2026-12-16 on. Older firmware stops the motors after `rt_hb`
(0.5 s) without a word from the Pi.

`mode` (the ESP32's) shows its side: 0 stopped, 2 motors on the ground, 3 lifting off, 4 flying, 6 landing by itself.

## When the page goes quiet

The knobs come from the page over Wi-Fi. When they stop (a gap, the tab closed, the computer asleep) a flying drone
hovers where it is, for as long as it takes: the panel's `pi.cover`
([fc-runtime.md](fc-runtime.md#two-computers-the-pis-program)) has the Pi fly on while `phase` is 3 to 6 or 8.

- After 0.3 s the sticks are let go. After `linkLost` (0.5 s) a move, a turn or an auto-tune under way ends, position
  hold comes on if it was off, and it holds its place and height. Still climbing out, it climbs to the lift-off height first.
- The page back: its knobs fly it again.
- **A tab opened again** starts with Arm off. That doesn't reach the motors: the Pi keeps every knob as it flies with it,
  tells the page, and the page shows Arm, Take off and the sliders as they are. From then on they are the page's. On a
  page without that program they stay as they are until you move one; Stop works either way.
- It lands by itself when the motors' pack stays under `awayVolts` (the design's battery limit, for the whole pack with the motors running: set it
  for your pack, 0 never) for `awayLowFor` (3 s), so that it comes down before the pack gives out. That needs something that
  measures the pack (`volts` shows it, 0: nothing does); without it, it hovers until the pack is empty and falls.
- `awayLand` (0: never) lands it after that many seconds without the page.
- During lift-off, before it has risen, it goes back to idle and stops. On the ground a quiet
  page stops the motors after about half a second. On the Manual throttle in the air it comes down by itself.

It holds its place on the downward camera's flow, which can't see where it started: it wanders slowly (about 0.3 m in
200 s in the simulator). Where the camera can't see the floor well it only holds level and height, and drifts.

So closing the page or pulling the Wi-Fi doesn't stop a flying drone. Take off (off), Stop, Esc and Arm off do, while a page
reaches the Pi.

## When the rangefinder is wrong

The ToF can read wrongly for a moment, stop for a moment, or look at a chair instead of the floor. The height comes from it,
the climb rate from the accelerometer:

- It counts from `tofMin` (0.2 m). Closer, it reads the drone's own feet, or noise.
- A reading more than `rangeStray` (0.12 m) from where the accelerometer says the drone is doesn't count until they have
  said so for `rangeSoon` (0.25 s), one over `rangeJump` (0.2 m) for `rangeSure` (0.8 s). Then it is another floor: the height is from there on above that one, and the height it holds
  moves along, so the drone stays where it is. The console says "the rangefinder reads another floor (or wrongly)".
- No reading moves the climb rate by more than `rangePull` (0.06 m) off would.
- The height control takes the throttle down by at most what `pushDown` (4 m/s²) needs, about 40 % of the hover.

- **Silent**, the barometer carries the height (`baroW`): it wanders by decimetres, and the drone with it. Silent over floor it doesn't
  know, it climbs to see again, for `hushMost` (3 s) at most. It says so after `blindSay` (4 s) and flies on.
- **Stuck or covered** (the cargo in front of it): at lift-off, a reading that stays what it was standing means "still on the ground",
  until the barometer says it is `baroUp` (0.4 m) up. Then the barometer flies it.

On the bench, with the accelerometer off by 0.6 m/s² as well: the sensor stuck at 8 cm, it goes up to 2.8 m at worst and comes back to 1.2; covered in
flight, 1.8 and 0.9; none at all, 1.8 and 1.1 (asked for 0.8 m).

Until 2026-12-10 half a second of readings 0.6 m too far was taken for a fast climb: the throttle went to 60 % of the hover,
and the drone fell or, correcting, shot up.

## On a rope

Held down by a rope, a cable's weight or a load, it **pulls on and stays up**, as high as that lets it:

- Asked to climb and not climbing for `heldAfter` (1.5 s), it says "something holds it down". It pulls with up to `heldMost` (85 %) of the
  throttle, so that the motors keep some to level it with; with all of it while it sinks.
- It lets go: the throttle goes back to what it was before, so it doesn't shoot up.
- More than it can carry: full throttle all the way down, and idle once it has stood there for `heldDown` (5 s).
- Descend and Take off (off) work as always.

Started hanging where the rangefinder already reads, its lowest height is `floorMin` above the floor, not above where it started.

Until 2026-12-16 it took being held under 0.5 m for having lost its height, landed, and idled in the air.

## The space around it

The Pi keeps a small model of where the drone is and what the floor is like (`space`, in the flight program). Every height and limit is taken from it.

**Three heights**, never mixed:

| name | from | shown as |
|---|---|---|
| above floor | the floor right under it | `height` |
| above start | where it lifted off | `aboveStart` |
| barometer | the air's pressure, from where it stood | the gauge's Barometer |

The floor under it (`floorAt`) is above start minus above floor. Over a table the first stays and the second drops.

**What corrects what.** Each has its own weakness, and is weighted by it:
- the accelerometer (with the ESP32's estimate) carries the height from one reading to the next; it drifts
- the ToF is right to a centimetre or two, but of the floor, not the height: a jump of over `floorStep` (12 cm) that nothing else
  felt is another floor, not a climb
- the barometer knows no floor, so it tells a climb from a step; it wanders and is noisy, so it weighs little (`baroW`)
- the camera: the picture grows as the floor comes nearer (`s.zoom`, from the same frames as the flow). Times the distance that is
  the climb rate. It counts where the ToF is silent, and just after a step
  (leaning, gliding over the floor grows the picture too, by 1.5 times the speed along the lean: that is taken out)

**The floor's map**: 16 by 16 squares of `mapCell` (0.25 m) that move along with the drone, each kept `mapKeep` (120 s). 0, 0, 0 is
where it lifted off, x ahead and y left as it faced then. `floorNear` is the highest floor around it and up to `mapAhead` (0.6 s) ahead.

### The limits

`floorMin` and `floorMax` hold in flight whatever the target is: the lift-off height, the climb stick, a command. The target
stays yours; the drone flies as close to it as the limits let it, and says "the floor limits it". `floorMin` counts from the highest
floor near it, so it climbs before it is over a table it knows. `floorMax` counts from the floor under it. If both can't be kept, the
lower height wins. Landing goes below `floorMin`. With `followFloor` 1 the target is kept above the floor, otherwise above the start.

It only looks down. A table it has never been over, and that no one told it of, it sees once it is over it: until then it may be
nearer than `floorMin`. Too near for the ToF to read (silent over floor it doesn't know), it climbs, never past `floorMax`, for `hushMost` (3 s) at most.

### What the ground adds

The Pi flies on its own map. A base (LiftLab on the Mac) has room for more, and sends back results as text commands to `dfb_pi`:

| command | what |
|---|---|
| `space floor X Y Z …` | the floor's height at these places, up to 40 a line. Fills only what the drone doesn't know |
| `space fix X Y Z SURE` | how far it is from where it thinks, in its map's axes, and one sigma [m]; Z 0: the height isn't said. Its map moves, and it flies back to the spot it holds at `fixPull` (0.15 m/s). Further than `fixMost` (1 m) isn't believed |
| `space map\|body\|goal\|off …` | a light map of what is around it, and where to go: [the live map](map-navigation.md#the-live-map). `s.near` on every step |
| `space` | what came so far |

LiftLab (`js/space.js`) keeps the whole flight's floor in 10 cm squares and sends back what the drone forgot as it comes near it
again.

It also stitches the floor from the downward camera's pictures and reads the drone's drift off it (`js/floor-match.js`):

1. The Pi sends small grey pictures while a page asks (80 × 60, 3 a second, as JPEGs of 1.5 KB; with Navigation 160 × 120, 4 a second, 3.8 KB, and the live map does this work: `runner/pi/cam_live.h`;
   `floorPictures` and `liveMap` in `defaults/settings.json`). The tick **Camera pictures** in Ground → Links turns them off; it's on for Wi-Fi alone unless you say otherwise.
2. Each is laid flat on the floor, at the place, height, lean and heading the drone had when it was taken.
3. It is compared with the floor stitched before, shifted up to 0.1 to 0.8 m (more the longer nothing matched) and turned up to 6°. Light and shade are taken out first.
   A match counts only where it is clearly better than anywhere else: a plain floor or planks all alike give none. Among tiles all
   alike the nearest one is taken while the drift can only be small.
4. Two matches that agree become a `space fix`, at most one every 0.7 s.

What is sewn in first stays, so a hover keeps to where it began. A heading that drifts is followed too, and the fixes are sent in the
drone's own, turned axes. What is in the picture wherever it flies (a leg, a power cable) is learnt on each flight and left out.

The stitched floor is as good as it is flat: things standing on it shift as the drone moves, and count as noise. Without pictures, or
with too little to see, the drone holds by the camera's flow alone, as before.

### The gauge

Ground → Telemetry → **Surroundings**: from above, the floor it has seen (its picture; grey level with the start, warm higher, blue lower), the drone and its
target; below, the same from the side along its nose, with the target height and, in green, where the limits let it fly. **Floor match** says how sure the last
match is, or why there is none.

## Lift-off

The ToF says nothing useful under `tofMin` (0.2 m). The camera's flow is poor close to the floor. So the first 20 cm
are flown on the IMU and the barometer:

0. **Which way is up.** The motors' start shakes the IMU: on 2026-12-16 it left the level 16° off, 2° still at take-off, and the drone slid away.
   So, standing, the level is the accelerometer's mean since the last hard shake (`shook`, `levelFor`), and Take off waits until that is
   known to 1.5° (`levelOk`: how far the two are apart, plus two standard errors). Unshaken that takes 0.2 s; after
   `levelWait` (2 s) it lifts off as sure as it is, and says how far off it may be.
1. **Spool.** The throttle jumps to just under the hover: `spoolThr` (30 %) the first time, `spoolFrac` (75 %) of
   the hover learned last time after that. Then it rises at `liftRate` a second. Level is held, with no I
   terms while it just stands there (a tilted floor would wind them up); once it comes loose it finds its balance ([staying level](#staying-level)).
2. **Off the ground.** It has risen once the height on the accelerometer passes `liftH` (4 cm) and the climb rate
   passes `liftV` (0.12 m/s). The hover throttle is learned from that moment, and goes on being learned in flight (`hoverLearn`). The throttle that lifted it, less what
   was added during the rise (`liftLag`), corrected for the upward acceleration, is the hover. With no rise by
   `thrMax` (95 %) after `liftGiveUp` (1.5 s), it says "no lift-off" and goes back to idle.
3. **Climb.** The climb runs on the hover just learned: height → climb rate → acceleration → throttle. Its height
   comes from the accelerometer along up, integrated from the ground. While standing it learned the accelerometer's
   offset, at idle, so the motors' shaking is in it. Their pull shifts it: while the ToF still
   reads just what it did standing, it goes on learning. It can't sink below where it stood. The barometer bounds the
   drift, gently.
4. **The ToF takes over.** The first good reading (over 0.2 m, tilt-corrected, delay-compensated) is the height
   from there on. For `rangeFast` (0.5 s) after that it is pulled hard (`hWFast`), then normally (`hW`). A reading far from
   the estimate (`rangeStray`) is doubted until a few agree. The camera's flow needs a range too: the Pi's position
   hold starts `holdAfter` (1 s) after the flow is good, at `minHeight` and up (`autoHold`).

The sticks work all the way up. A drift seen during lift-off can be flown out with the move keys: until the Pi holds,
they lean the drone directly. If the ToF never reads, or stops reading in flight, it says so after `blindSay` (4 s) and
flies on ([above](#when-the-rangefinder-is-wrong)). What stops the motors meanwhile: [the table](#what-stops-the-motors).

On the bench with the default settings, it leaves the ground about 1.5 s after Take off and reaches 0.8 m without
overshoot (0.79 m, climbing at most 0.45 m/s). The second lift-off is quicker (about 1.1 s).

## Staying level

The ESP32 keeps it level with P, I and D (Tuning, Level). Too much of them swings, whatever the drone is doing, because the
motors answer late. What else it does:

| | what it does | set it |
|---|---|---|
| a lean asked for | goes there at `leanQuick` (1/s), and the D works against the turn it has beyond that one: the motors are pushed at once. It goes round no loop, so it makes no swing | constant `leanQuick`, 20 |
| near full throttle | a motor answers more there: the gains come down as the throttle goes past the hover's (once it has hovered `hoverLearn` s and knows it) | constants `thrGain` (0: off), `thrLeast` |
| an uneven weight, a weak motor | the I finds the balance, as a **share of the lift**: a weight off the middle takes as much more from the motors on its side as all of them carry. So it stays right as the throttle goes up and down | slider I |
| no room left | at full throttle the throttle comes down by what the correction needs, then goes back up: level comes before height | |
| each thing it does | its own P, I and D, as multiples of the sliders': hovering, moving (a stick, a command, braking), landing | constants `gainHover`, `gainMove`, `gainLand`: [P, I, D] |
| pitch | roll's gains times this: the axis that is heavier to turn takes more | slider **Pitch, times roll** |

On the bench set up as the real drone (measured in flight, 2026-12-16), with P 0.16 and D 0.04: a 15° lean takes 0.17 s
(0.55 s before), and it wanders less in a draught. At full throttle a knock is gone in half a second, where the same gains
all the way keep swinging. Auto-tune's gains are its own for each axis: **Pitch, times roll** leaves them alone.

**Lifting off it finds its balance, the way it is.** The throttle goes up steadily (`liftRate`), and the low side gets more of
it. Nothing is learned while it just stands there: that would only wind up against the ground. Once it has come loose (it leans
`looseBy` from how it stood), a strong I finds the push that keeps it level, until `liftGainFor` s after it is off the ground,
and fades over as long again. P is then at least `liftP` (6) times D, and I at least `liftI` (6) times that: from the D, which is what keeps it calm, so soft sliders
lift off well too. It goes to level from how it stood, within `looseTau` (0.4 s): asked for level at once, a drone that rocks on
its feet swings past it as it lifts, and sets off backwards (14:15 on 2026-12-16). Standing over `standLean` off level it is on a
slope, and goes to level at once. Until it holds its place it brakes the speed its leaning gave it (`liftBrake`).

On the bench, on feet, set up as the real drone:

| | before | now |
|---|---|---|
| nose 6.4 mm too heavy, P 0.06 (the flight of 2026-12-16, 13:29) | tips 33°, 8 m/s | 5°, 0.3 m/s |
| a motor 15 % weak | 16°, 4 m/s | 5°, 0.5 m/s |
| off a ramp, 10° | 12°, 0.9 m/s | 4°, 0.5 m/s |
| nose 6.4 mm too heavy, the throttle up and down hard | 10° | 2° |
| rocking 4° on its feet | 0.22 m/s backwards | 0.06 m/s |

Where the weight really sits shows on Ground → Telemetry → **Airframe** (`js/balance.js`): the middle of the motors' thrusts while
it flies, also in a flight log played again. It moves from flight to flight when the battery does; a weak motor shows there too.

**The IMU drops out?** A loose wire fails a reading now and then, more so once the motors shake it.
- On the ground: no Arm if it hasn't answered for `imuSure` (1 s), no Take off if more than `imuMiss` (2; 0: it never refuses) readings were missed since Arm.
- In the air it flies on. For `imuHold` (0.02 s) it goes on pushing as it did, then it keeps the balance it had, until the next reading.
- Silent for `imuDeaf` (0.1 s), it goes gently down on `imuSink` (92 %) of its throttle, and flies on as soon as it answers. After `imuFly` (3 s) the motors stop.

On the bench, nose heavy and a motor weak: 300 ms without it tips it under 1°; gone for good at 0.8 m, it lands at 1.2 m/s (the motors off: 3.9).

What it can't do: lift a corner that needs more than its motor has. It then stays down and says so ("too much on one side?").

That drone wobbled on roll 7.7 times a second with P 0.25 and D 0.08. The D did it: a swing of 5 a second or more wants less D.

## Holding its place

The Pi holds the drone over one spot on the downward camera's picture (`pi`). Its own P, I and D are sliders, read all the
time, so tune them in the hover:

| slider | from to | by default | |
|---|---|---|---|
| **hold P** `holdP` | 0 to 8 | 4 | m/s² for each metre off the spot: how hard it goes back |
| **hold I** `holdI` | 0 to 4 | 1.5 | m/s² a second for each metre: leans it against a draught, or a level a little off (at most `holdIMax`, 1.2 m/s²) |
| **hold D** `holdD` | 0 to 6 | 3.5 | m/s² for each m/s: the brake. Swings slowly past the spot: raise it, or lower P. Trembles: lower it |

The most it leans for that is `holdLean` (0.26, 15°).

### How sure it is of where it is

The camera's speed is some 50 ms old, 30 times a second, and noisy, and now and then it doesn't come. So the program keeps
an estimate of its own, and of how far off that may be (`flowSpeed`, `flowCorrect`: a Kalman filter):

- Between frames, and without them, the speed runs on with the lean. Calm, its doubt grows slowly (`coastV`, `coastA`):
  it flies on for nearly 3 s. Leaning hard it grows faster (`coastLean`), pushed at once (`coastPush`: the accelerometer
  feels what no lean explains).
- Each frame corrects it by as much as it is worth against that doubt: less when the picture is poor (under `flowFull`), from
  high up, moving fast, or while the turning changes. It is compared with the speed, and the gyro, of the moment it was taken
  (`gyroLate`: the gyro comes 20 ms after the camera).
- No distance for up to `rangeKeep` (1.5 s): the last one, and the climb since.
- It holds more softly the less sure it is, and gives its place up (`holdState` 3, "position hold lost") once its speed may be
  off by `unsure` (0.35 m/s). Sure again, it holds where it then is.

`holdSure` (1 sure, 0 lost) is the haze round the drone on the Surroundings gauge.

It also watches that the picture moves the way the gyro turns (`flowAxes`). When that says the camera is turned a quarter or
a half from where the design has it, every correction would go sideways: it doesn't hold, and says "the picture moves as if
the camera were turned 90 deg" (the gauge: Camera turned, `holdState` 4). Then measure it again: Computers → Calibration, and Send.

The hold can be only as firm as the level loop under it can follow: the level's P over its D, or 0.28 of `leanQuick` where
that is more. Where it is low (auto-tuned gains often), the hold's D flies at no more than `holdLevel` (0.42) of that, with P and I down along; the console then says
"position hold: softer than its sliders". While auto-tune swings the drone, the hold is at most `tuneHoldP` and `tuneHoldD`.

On the bench, with late and noisy frames, a level 1.2° off and a draught, it wanders 18 cm and stands 5 cm off its spot, and
a shove of 0.6 m/s is gone in 1.5 to 4.5 s, as the draught left it. Before 2026-12-10 (P 1.5, D 2, no I) that was 26 cm, 27 cm and 5.1 s.

**When it drifts**, look at Ground → Telemetry → Surroundings (and the purple target on the Flight gauge):

| the gauge | the drone | so |
|---|---|---|
| on the target | drifts | its speed estimate is wrong: the camera (Camera %, light, floor), its calibration, or the range |
| off the target, coming back | drifts and returns | the hold works: raise `holdP` or `holdD` |
| about 0.5 m off and staying | drifts | the hold can't keep up. Past `leash` (0.5 m an axis) the spot is dragged along. Is the lean at its most? A draught, a level that is off, or `holdLean` |
| off the target, the lean target level or the wrong way | drifts | the camera's axes or the level |
| Waiting, Lost or Off | drifts | it holds no place: see Camera and Range |
| Camera turned | drifts | the camera sits otherwise than the design says: Computers → Calibration, the flow step, then Upload |

The Pi shows for it `rollGoal` and `pitchGoal` (the lean asked for, °), `speedFwd` and `speedLeft` (its own speed, m/s), beside
`forwardM`, `leftM` and `heightGoal` (where it is going: the lift height while climbing, the floor while landing).

## The oscillation guard

The ESP32 measures how much each axis (roll, pitch) swings: its turn rate with the slow part (the flying) taken out.
It shows the swing's size (`oscR`, `oscP`, rad/s) and frequency (`oscHzR`, `oscHzP`). The Pi watches these.

A swing over `oscWarn` (0.6 rad/s) for `oscHold` (0.4 s) is an oscillation. On each one the Pi does this:
- a buzz (`oscBuzzHz`, 30 Hz and up) is the D term shaking the motors on the gyro's noise: it cuts D alone, twice
  (×0.64), and leaves P and I, the level, as they are. Before 2026-12-12 it cut P too: the real drone's pitch buzzed at
  75 Hz, four cuts left P at 41 %, and the drone sat 6° nose down for two seconds without coming back.
- slower, it cuts that axis's P, I and D together by `oscCut` (×0.8). Most oscillation on a small drone comes from the
  loop's delay, and only less gain all round cures that.
- it cuts the part that swings again: D for a fast swing (`oscFastHz`, 9 Hz and up), P and I for a slow wobble
  (under `oscSlowHz`, 2 Hz)

It cuts at most once every `oscGap` (0.5 s) and never below `oscMin` (30 %) of the gain. After `oscCalm` (3 s) of
calm, the gains creep back at `oscBack` a second. They return only to just under where it swung (`oscCeil`, 90 %), a
ceiling that itself lifts very slowly (`oscRelax`). A gust is forgotten; a real oscillation isn't flown into again
straight away. Disarmed, it forgets its cuts: each flight starts from the gains as given.

It leaves an axis alone while a stick moves it (and `oscQuiet`, 1.2 s, after: braking hard is no wobble), during auto-tune, and on the ground. The
Pi shows how far each axis's gains are down (`guardR`, `guardP`: P or D, whichever it cut further) and the number of cuts (`guardCuts`), and logs each cut with the
swing and the new scales. The gains go to the ESP32 as auto-tune's do (`rollP` … `pitchD`). Switch the
guard off to fly the sliders' gains as they are.

On the bench, a drone 15 ms slower in its loop than the default gains suit oscillates at 4.7 Hz, ±15°. With the
guard on, two cuts (to 60 %) make it level. D turned up to 0.3 buzzes fast: the guard takes D down most, and it calms. A 75 Hz buzz on pitch: D to 30 %, P and
I kept, level all the while.

## Testing it

`node tools/test_flight_pi.js` flies it on the bench (`tools/flight_pi_bench.js`, with a ToF that reads from
0.12 m). It checks:
- the sizes, and that the Pi sets at most 16 knobs
- the motor test
- calibration and arming refusals, and an Arm that comes with Run
- each idle transition within one step of the Pi, never through a stop pulse
- a stale IMU (the ESP32 never starts a motor), and one that drops out in the air, for a moment or for good
- the arming order and levels
- lift-off, hold and the four sticks
- the page quiet: short and long gaps, during lift-off, on the ground, on the manual throttle
- a rope, a cable or a load that holds it down, and lets go; a start in the air
- landing and a second lift-off
- Arm off in flight
- a drift corrected during lift-off
- a drone too heavy to lift
- no ToF at all, one that is stuck or covered, and the 14:39 flight's
- the Pi's program stopping, and the knobs stopping, in flight, and the Pi dead: the ESP32 comes down by itself, and flies on when it is back
- the rangefinder wrong, gone, or over a box or a table's edge (`rangeFault`)
- position hold with late, noisy frames and a draught (`roughAir`), also with slow motors, a slow link and auto-tuned gains
- the camera held up as on a real flight, gone, back, or mounted 90° off (`frameGate`, `cameraTurned`)
- the sticks at full, with a low agility, and on soft level gains
- its lift-off on its feet: heavy on one side, with weak motors, off ramps, on soft gains and a slow link
- a drone that answers as the real one: how soon it leans, pitch's own gain, a knock at the hover and at full throttle
- a cable that carries half its weight at lift-off
- a 15 ms delay each way between the Pi and the ESP32 (`flightBench({ piLag })`)
- auto-tune, with and without that delay
- the oscillation guard, both ways

`node tools/flight_pi_bench.js` flies it once and prints what it said.

On the drone hanging on a rope, Manual throttle tests the level loop without the height loop. Arm, then Manual on,
then raise the throttle slowly. It barely moves under 30 %.
