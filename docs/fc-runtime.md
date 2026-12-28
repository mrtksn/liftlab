# The runtime: the ESP32 runs your functions, and nothing else

The ESP32's firmware is the runtime, and only that: there is one firmware (the flight firmware with its C flight
code, `mode=flight`, is gone). The C on the ESP32 knows nothing about flying, or driving. It:

1. reads the sensors,
2. runs your program, one call of `tick` per loop (1 kHz by default),
3. sends the pulses `tick` returns to the output pins,
4. and has one safety surface of its own: **panic**, which holds every output at its safe pulse.

Everything else, arming included, is a function you write. The program is written, run and debugged in the
**FC lab** (`fc-ide.html`; in LiftLab, Computers → **FC lab**): files of functions, a console for `log()`, the call trace of any step, a panel of knobs
the program declares, and a bench that flies the program on a simulated drone in the browser before it goes to the
real one.

## Getting started

1. Open the FC lab (`fc-lab.html`) and its **IDE** (the header's button, or Formulas → **Open the IDE**): it opens
   over the lab, and **Close** goes back with everything carrying on. It starts with a small project: `tick`, `armDisarm`, a
   panel with an arm switch and a throttle slider, and no control at all: armed, every motor gets the slider.
2. **Bench** (the default): **Load on the bench** loads it on the simulated drone. It starts with the motors stopped: **Run**,
   then the arm switch (with the throttle at the bottom), then the slider. Write the stabilizer here first.
3. **Drone**: the ESP32 needs this firmware (LiftLab's installer, Computers → Install, over USB: then its wiring),
   and the Pi `dfb_pi` (`tools/deploy_pi.sh`). An ESP32 still on the old flight firmware shows as "old firmware" in
   the IDE. Run `runner/ground/wifi_bridge.py --drone PI`, then in LiftLab **Connect to drone** (top right) (the FC lab
   inside LiftLab uses that connection; the standalone `fc-ide.html` has its own Connect). Then **Send the design's
   program** (or the lab's **Send changes to the drone**) and **Run**. Esc panics the runtime.
4. With the props on, tie it down first: the bench's rope is there to rehearse that.

## Settings

The runtime starts with the program it keeps (or none), panicked: every output at its safe pulse until Run. A program
that takes over is kept in flash (the `prog` partition after the app, runner/fc/esp32/partitions.csv) once the outputs
are held: at once when it was sent on the ground, at the next halt when it was sent in flight (writing flash stalls
both cores). `forget` (while panicked) clears it. The telemetry's PROG is the running program's id (rt_image_id: the
image's FNV-1a hash folded to 24 bits) and its flags' 64 says it is the kept one, so LiftLab tells whether the drone
runs the design's program, and drives it after a restart without sending it again. Firmware older than the partition
needs a full install once (the installer writes the partition table); until then programs run but aren't kept. The
ESP32 takes settings over the link (`show`, `version`, `power`, `scan` while panicked, any `key=value` of its wiring,
`save`, `reboot`, `defaults`); through the Pi, `liftlab send flight esp32 LINE`. The old firmware's own settings
(`radio=`, `bind=`, `level=`, `vref=`, `mode=`, `crsf=`, …) are answered "not used any more" and taken as done, so an
older page's wiring still installs. Its saved settings keep their layout (hw_config v21), the retired fields unread.

The Pi's `dfb_pi` is the plumbing beside it (runner/pi/dfb_pi.c): the serial link, the lab port the IDE talks through,
the Pi's own program (`pi`), the flow camera's readings and a rangefinder, the design's files (`wiring`, `readout`),
and `status`, `power`, `height`, `flow` on its command port. The navigation, learning, supervisor, autotune, the
pilot's radio and the text sticks that used to run there are gone.

## The program

A program is a project of files:

| File | What it is |
| --- | --- |
| `tick` | the entry: `function tick(st, s, knobs, dt)`. The runtime calls it every loop. |
| any number of others | your functions, one per file (`function pid(...) { ... }`). Any file may call any other; they are compiled into `tick` where they are called (no recursion). |
| `panel` | JSON: the knobs the IDE shows (sliders, switches, buttons) and the values `tick` shows (charts). |
| `constants` | JSON: numbers the functions read as `C.name` (masses, positions, gains). Compiled in; change one and send again. |

The library (read only): `add sub scl dot crs nrm unit m3v m3T m3m qmul qmat qnorm matToQuat clamp`, `Math.*`, `G`,
`D2R`, `R2D`, and in `tick` `OFF` (below), `motorAngle(s, i)` and `motorSpeed(s, i)`: how far the motor on output `i` has turned [rad]
and how fast it turns, by its encoder or its own word, whatever its name; null when nothing says.

### What `tick` gets

`st` is its memory between calls (every field starts absent: `if (st.armed == null) st.armed = 0`). A function of
yours keeps memory by being given a part of it: `pid(st.roll, err, rate, dt)`.

`s`, the sensors, in the chip's own axes, calibrated (biases and scales as the IMU calibration set them) but not
turned to the drone's axes (that is the program's job, from its constants):

| field | unit | |
| --- | --- | --- |
| `t` | s | time since the runtime started |
| `gyro` | rad/s | 3 |
| `acc` | m/s² | 3, specific force (reads +1 g up when still) |
| `imuOk` | 0/1 | this sample is new |
| `mag` | µT | 3, or null without a compass |
| `baro` | m | pressure altitude, or null; `baroNew` 1 on the step a new reading came |
| `range` | m | the rangefinder, or null (−1 out of reach) |
| `vbatt` | V | the motors' pack, or 0 |
| `panic` | 0/1 | the outputs are being held safe (what `tick` returns isn't sent) |
| `linkAge` | s | since the IDE's last knob frame |
| `outputs` | | the number of output channels wired |
| `flow` | | the camera's flow from the Pi, or null (only when `tick` reads it) |
| `dev` | | the design's own devices by name (`s.dev.humiditySensor1.humidity`), each null until it has a reading; only when `tick` reads it. A device's driver in code comes with the program and runs in the sensor task (docs/types.md, "Drivers"). A joint's motor is there too if it says something: an encoder's `angle` and `speed`, a bus motor's own words (docs/types.md, "Motors") |

`knobs`: the panel's knobs by name (`knobs.throttle`, `knobs.arm`), as the IDE last sent them.

`dt`: the time since the last call [s].

### What `tick` returns

```js
return { out: [1000, 1000, 1000, 1000], show: { roll: r, pitch: p }, panic: 0 };
```

- `out`: one value per output channel, in the wiring's order (the propellers' motors, the servos, then the joints' other
  motors). A pulse in µs for an ESC or a servo (held to 500–2500), a duty 0–1 for a brushed motor's MOSFET, −1–1 for a motor on
  a bridge, and for one on a bus its command's unit: rad, rad/s, N·m or a duty. `OFF` lets a joint's motor go (a propeller's
  stops). Missing channels get their safe value.
- `show`: the values the panel declares, charted live.
- `panic`: 1 asks the runtime to panic (it latches like any other).

### The panel

```json
{
  "knobs": [
    { "name": "arm", "kind": "switch" },
    { "name": "throttle", "kind": "slider", "min": 0, "max": 1, "step": 0.01, "value": 0 }
  ],
  "show": ["roll", "pitch", "yaw", "m1", "m2", "m3", "m4"]
}
```

A knob's value goes up with every knob frame (20 times a second while the IDE is connected); a press of a button is 1
in three frames in a row (150 ms), so a datagram lost on Wi-Fi doesn't lose the press. Read a button by its rise (0 to
1: `knobs.go > 0.5 && st.goHeld === 0`), and it's one press however many frames carry it. In the panels a button is a
key (Press, then Sent), a switch a toggle that stays lit while on, and each press is in the console.

**Tags** keep a long panel and the constants in order. Each knob names its `tag`; `tags` says where LiftLab shows each, and
what its constants are:

```json
{
  "tags": [
    { "name": "Level", "tab": "tuning", "about": "Keeps it upright.", "constants": { "iMax": "the most I may add" } }
  ],
  "knobs": [{ "name": "kp", "tag": "Level", "kind": "slider", "min": 0, "max": 2, "value": 0.9 }]
}
```

- `tab`: `control` is the Control tab on the right (what you fly with), `tuning` the Tuning tab on the left, `lab` only
  the FC lab (knobs the Pi sets). Every constant is in the Tuning tab, whatever its tag's tab.
- A program without `tags` is grouped by the ones LiftLab's own programs give the same names.
- A knob without a tag is in the Control tab. A constant no tag names is listed under its own heading.

**A control's part in driving or flying**, so that LiftLab's keys and buttons fit every program:

- `stick`: `throttle`, `roll`, `pitch`, `yaw` or `climb`, on a slider the keys move. For a robot that drives, `pitch` is ahead, `yaw`
  turning and `roll` sideways.
- `pilot`: `arm`, `fly`, `hold`, `home`: the button on the 3D view that works it.
- `view`: `true` on a button or a switch puts it on the 3D view, above LiftLab's own, until you arrange the view's buttons yourself.
- `with`: a constant's name. The control is there only while that isn't 0 (or a list with nothing else): Sideways with `wheelLeft`,
  so only for wheels that go sideways.

**What it is doing**: `"state": { "show": "mode", "says": ["Disarmed", "Standing", ["Stuck", "bad"]] }` names each value of one of `show`,
from 0, and how it looks (`good`, `warn`, `bad`). The Motion tile and the 3D view say it. `"rights": [1]` lists the values while which it gets up by itself after a fall: then the
page doesn't ask for a Reset. `goals` names what else the page reads of a program:
`"goals": { "speedForward": "speed" }`.

**It balances**: `"balances": true` says that the program keeps the robot up on wheels that couldn't carry it alone, so the design's check
counts its weight on them and doesn't call it tipping over.

**Filters**: a knob's `filter` says which filter it sets, so the Tuning tab can draw what the filters leave: `lowpass` (once)
or `lowpass2` (twice in a row), `dterm` (once more, for D), `notch` (its frequency) and `width` (the notch's), all in Hz; `follow` is a switch: the notch finds its
frequency itself, and the program says where it is with `log('samples notch', 4, number, [hz])`, 4 times a second;
`auto` is a switch: the program tunes them itself, and says what it found with `log('samples filter', 2, number, values)`: the low-pass [Hz], then for
roll and pitch the noise raw and left, how late it answers [s], how strongly, how far off that may be, and what is left of the gains (`steady`);
`record` is the button that records. From 160 up a low-pass counts as off, under 50 a notch does.

**A recording** goes out as log lines: `log('samples gyro', rate, first, values)`, with the samples a second, the number of the
first sample in this line, and 50 samples as `[x, y, z, x, y, z, …]` in rad/s. `gyroRecord` in
`defaults/programs/flight-pi.json` does it.

## How big a program can be

The runtime keeps two program slots (the running program and the next one), each with its steps and its memory (the
program's memory, inputs and working space), and a buffer for an image as it comes. At start it takes the largest of
these sizes that its RAM allows with 64 KB left over for the rest of the firmware:

| Size | Steps [words] | Memory [numbers] | Image | Needs | Which board |
| --- | --- | --- | --- | --- | --- |
| extra | 8192 | 2048 | 40 KB | ~173 KB, +40 KB for the copy kept in flash | an ESP32-S3 with firmware from 2026-12-28 on |
| large | 7168 | 2048 | 40 KB | ~165 KB, +40 KB | an ESP32-S3 with older firmware (and likely the C3) |
| middle | 5120 | 1536 | 28 KB | ~130 KB, +28 KB | a classic ESP32 if the large doesn't fit |
| small | 3072 | 1024 | 16 KB | ~100 KB | the last resort, and every firmware before the sizes |

The boot log says what it found and took (`memory: … bytes of internal RAM free`, `the runtime takes programs of up
to …`), and so does the status line `runtime size: 8192 words of steps, 2048 numbers of memory, 40960-byte images;
64 knobs; esp32s3, PSRAM 0 KB`. The IDE and LiftLab's drone link read that line and check a program against the drone's own size
when they send it. A board that hasn't said its size runs an older firmware, so it gets the small size. As a program
compiles it is checked against the extra size, and the IDE's bench runs it with that size too. An image is about 5
bytes for each word of steps (the constants and the self-test come with it). The Pi passes on programs up to 256 KB
(`runner/pi/lab_tap.h`): its own program may be that big, an ESP32's is checked against its own size.

**Knobs and shown values.** A panel may have up to 64 knobs (`RT_KNOB_MAX` in `runner/fc/rt_core.h`). A `dfb_pi` from before
the `i` flag 16 (`lab_tap.h`) passes 49 on, and the page refuses to send more to it. A firmware whose
status line doesn't say its knob count takes 32, and the IDE and LiftLab check a program against that. Knobs come in
from the Pi, 100 frames a second, each with as many knobs as the panel has: 64 is about 26 KB/s of the 921600-baud
link's ~92 KB/s. `tick` may show 32 values (`RT_SHOW_MAX`): they go out in its telemetry, 200 frames a second, and that
direction already carries about 55 KB/s. A function is copied into every place it is called, so calling a big one from many places costs
steps. The starters use 76 numbers and 142 words; both position holds are under 3072 words, and the
[driving program](drive-program.md) (5108) fits the middle size; the [balancing program](balance-program.md) (6413) needs the largest.

**Where the S3's 512 KB goes.** The 156 KB once quoted here was measured on the old flight firmware, with Wi-Fi,
Bluetooth and the flight core built in. Without them, the CI build (ESP-IDF 5.3.2) has about 69 KB of code in IRAM and
11 KB of static data. The instruction and data caches take 16 KB and 32 KB, and the ROM keeps about 26 KB. The heap
starts at roughly 300–350 KB, before the tasks and the UARTs' buffers. These numbers come from the app image's segments,
not from a board: the boot log's `memory:` line has the real figure.

**PSRAM.** The running program stays in internal RAM. Each tick reads its steps and memory there in a cycle or two;
PSRAM sits behind the cache, so it is slower and its timing is uneven. The next program's slot stays internal too,
because it runs beside the running one for a second and then takes over. The link task is the only reader of the
cold buffers: an image as it comes, its copy for the flash, and a trace frame. The firmware puts these in PSRAM when
the heap has some, and in internal RAM otherwise. The builds don't turn PSRAM on, since the sizes above don't need
it. Turning it on needs the module's PSRAM mode: octal for an N16R8 or N8R8, quad for an N8R2. Add
`CONFIG_SPIRAM=y`, `CONFIG_SPIRAM_MODE_OCT=y` (or `_QUAD`), `CONFIG_SPIRAM_IGNORE_NOTFOUND=y` and
`CONFIG_SPIRAM_USE_CAPS_ALLOC=y` to `runner/fc/esp32/sdkconfig.defaults.esp32s3`. With `USE_CAPS_ALLOC`, only the
buffers that ask for PSRAM get it. On an octal module this also takes GPIO 35–37.

**Time.** A tick costs about 0.12–0.15 µs a step on an S3 at 240 MHz (an estimate: the step loop is in IRAM, the
steps and memory in internal RAM, and a simple step is ~30 cycles). A function like `sin` or `atan2` costs about a
microsecond. The worst path through a program is about a third of its words in steps: the IDE shows it as "steps at
most a loop". So a 6000-word program's worst tick is about 2000 steps, roughly 250–350 µs with the firmware's own work,
and a 7168-word one about 400 µs. For the first second after a program is sent to a running drone, both programs run
each tick, which doubles that. Both fit in the 1 kHz loop's 1000 µs. The status line gives the real figures: `tick N
steps`, `loop N us`, and `worst N us since the last status`. To time a program, send `show` twice while it runs: the second answer ends with the worst tick in between.

**Flashing.** These sizes come with the firmware, so the drone needs the new build once: from CI (docs/deployment.md),
then over USB with LiftLab's installer (Computers → Install), or with esptool from the bundle's folder:

```bash
cd firmware/esp32s3-flight && esptool.py --chip esp32s3 -p /dev/cu.usbmodem1101 write_flash @flash_args
```

The flash layout is the same, so the settings and the program kept in flash stay. The Pi needs no update. If the
runtime can't get even the small size at start, every output stays at its safe value and the boot log says so.

## In the IDE

The header always has **Send changes to the drone** (or **Load changes on the bench**): it compiles and sends the
whole project, and is enabled only when something changed since the last send (a dot marks each changed file, a bar
each changed line); **Discard changes** goes back to what was last sent. The drone's state reads **No program**,
**Ready** (the program runs, the motors at their stop pulse), **Running** (its outputs go to the motors), **Halted**
(something stopped it: the page went quiet, the program asked, ticks too slow) or **Error** (the program failed).
**Run** sends the program's outputs (and restarts a program that failed); **Stop** (Esc) is the panic below.

## Panic

Panic holds every output at its **safe value**: an ESC's stop pulse (`esc_us=MIN,MAX,STOP`, else MIN), a brushed motor's 0,
and a joint's motor as its card says: its zero (a servo's middle, a wheel standing still), held where it was, or let go. It latches. It is set by:

- the IDE: **Panic** (or Esc), any time;
- the link going quiet: no knob frame for `rt_hb` seconds (0.5 by default; `rt_hb=0` turns it off). A Pi program can
  keep the frames coming while it flies (`pi.cover`, [Two computers](#two-computers-the-pis-program)). In flight it needn't
  stop it at all: `cover`, below;
- the program: a trap (a list overrun, a step limit), a result that isn't a finite number, `panic: 1`, or a `tick`
  slower than two loop periods ten times in a row.

**A program that copes by itself.** In the air a quiet link shouldn't drop a drone, and a rover on a slope shouldn't be let go. The
panel says when the ESP32's program sees to that itself: `"cover": { "show": "mode", "is": [3, 4, 5, 6] }` (one of `show`, whole numbers
under 24). While that value is one of `is`, a quiet link and slow ticks are only said ("the program goes on by itself"), for 120 s at
most. The program sees `s.linkAge` and should come down, or stop, by itself; `"says"` puts in words what it does then. It is told
to the ESP32 every second (`RT_CTL_COVER`): by the Pi, when the program has a part there (it needs `pi.cover` too), else by the page, once
it hears that this very program runs. Firmware from before 2026-12-16 ignores it and stops the motors. When the Pi's own program
fails in flight, the Pi goes on sending its frames, with the panel's values, for as long.

While panicked the program goes on running (unless it trapped) with `s.panic = 1`, so the sensors, the console and
the charts carry on; its outputs aren't sent. **Clear** in the IDE ends it, if a program is loaded and running. A
program that trapped is stopped: **Restart** runs it again from a fresh memory, or send another.

## Sending a program

As in the flight firmware: the ESP32 checks every step of it (it can't touch anything outside its own memory), runs
its self-tests, and then, if another program is running, runs it beside that one for a second on the same inputs (its
answers unused; a trap rejects it). Then it swaps, keeping the memory fields of the same name. With no program
running it starts at once.

The design's drivers in code (its sensors', its power monitor's, its bus motors') go in the same upload, after the program,
and change with it at the swap. One that can't be right (too big, a step it may not take) rejects the program with it.

## Debugging

`log(...)` prints to the IDE's console, with the step, the time and the line: `log('roll', r, 'rate', s.gyro[0])`.
Strings are labels; the values are numbers, vectors or records. On the drone each `log` line sends at most 20 times a
second (the console says how many it dropped); on the bench, every time.

The **trace** of a step is every call in it: each function's arguments, what it returned and how many steps it took,
as a tree. On the bench every step is traced; on the drone the IDE asks for the next step's (or the next N), or for
the first step after a `trace()` in the program.

The **bench** runs the program in the browser on a simulated drone made from the loaded airframe, tied to a rope if
you like: Run, Pause, Step, and breakpoints on lines. It uses the same compiled program and the same step runner
the ESP32's is checked against.

## The IDE

- **Project** (left): `tick`, your functions (**+ Function**; ✎ renames it and its calls, × deletes it), and the
  settings files: `panel`, `constants`, `bench drone`. **Save…** keeps the project as a preset or a
  JSON file, **Load…** opens one ([fc-lab.md](fc-lab.md)); the page also keeps what you have.
- **Editor**: errors show as you type (the line in red, the reason under the editor, all of them in **Problems**).
  ⌘↵ checks, ⌘⇧↵ runs or sends, Tab indents. Click a line number for a breakpoint (on the bench).
- **Usage** (right, at the top): what the program takes of the ESP32 and of the Pi, against what they have room for.
- **Console**: every `log()` with its loop, file and line (click it to go there). **Hold** stops it scrolling.
- **Trace**: a loop's calls as a tree, each with its inputs, its result and its steps. On the bench every loop is
  kept (the last 600: drag the slider back); on the drone **Trace 10 loops** asks for some, and **On trace()** keeps
  the loop where the program calls `trace()` (and the bench pauses there).
- **Scope**: the values `tick` shows, and the outputs (hidden at first: microseconds beside your 0–1 values), over
  the last 10 s.
- **Panel** (right): the knobs the panel file declares. Each target has its own: the bench's don't reach the drone.
  They start at the panel's values on every load, and the drone's start off and down on every connect. **Panic** (or
  Esc, anywhere on the page) panics the bench and the drone, and turns the switches off and the sliders down, so a
  **Clear** doesn't send the motors straight back to where they were.
- **Bench**: **Run** / **Pause** (F8), **Step line** (F10), **Step loop**, **Reset** (on the ground, fresh memory).
  Paused, the card on the right shows where, the memory (`st`) and the knobs.
- **Library** (left): functions of your own, kept on this computer for any project: open one to edit it, **+** puts
  it (and the library functions it calls) in the project.
- **Available here** (beside the code, ⌘I): what the open function can use: its inputs (`s` with units, the knobs,
  `st`, `dt`), what it returns, the constants, the other functions and the built-ins. A click puts one at the cursor.
- **AI** (in LiftLab, the dock's last tab): LiftLab's AI agent. It reads the program and what each function can use
  (`js/agent-program.js`), changes files only when the whole project still compiles (into this editor, unsaved, with an
  Undo in the chat), saves it to the design, and runs it in the simulator (Run, Stop, knobs, what it shows and logs).
  It never drives the real drone.

The bench drone (the `bench drone` file) is LiftLab's figures for the real one: 297 g, its inertia, four motors
8.5 cm out each way, 1.25 N each, ESCs at 1000–2000 µs that run only after a second at their minimum pulse, the
sensors' noise and the gyro's bias, and a rope 40 cm long from the ground under it. Its IMU is in the body's axes
(`imu`: the chip's axes from the body's, if yours sits turned). Being tied down is visible in the readings: a taut rope
pulls, so the accelerometer no longer reads gravity alone (a stabilizer that trusts it there leans a little, as the
real one will).

The functions are the JavaScript of the simulator's formulas (rn-parse.js): numbers, fixed arrays, lists, records,
`if`/`for`/`for … of`/`while`, functions inside functions, no recursion, no strings but labels. Memory fields are
absent until set; `if (!st.x)` is JavaScript's (absent, 0 or NaN).

No drone at hand, but the Pi's side to try: `runner/pi/test_rt_lab --serve` runs a fake ESP32 runtime behind the real
`dfb_pi` (build it as `runner/test.sh` does), and says how to bridge it.

## The link

New frames (`runner/rn_link.h`), beside the flight firmware's:

| frame | way | payload |
| --- | --- | --- |
| `RN_LINK_RT_IN` 16 | to the ESP32 | sequence (u32), then the knobs as floats: the heartbeat too |
| `RN_LINK_RT_CTL` 17 | to the ESP32 | one u32 command: 1 panic, 2 clear, 3 restart, 4 trace the next N steps (u32 N) |
| `RN_LINK_RT_TEL` 0x8B | from | the step, its time, the state (flags: 1 panic, 2 stopped, 4 a program, 8 a new one beside, 16 a trigger armed, 32 wants flow, 64 kept), the program's id, the sensors, the outputs sent and `show` (every 5th step at 1 kHz) |
| `RN_LINK_RT_LOG` 0x8C | from | log records: step, site, values |
| `RN_LINK_RT_TRACE` 0x8D | from | a traced step: its records |

The Pi (`dfb_pi`) passes them between the ESP32 and the IDE (its lab port, `docs/fc-lab.md`).

## Light sleep

While no program runs, the Pi puts the ESP32 into a light sleep to save the battery (`runner/pi/esp_sleep.h`; on by
default, after 30 s; set in the FC lab's **Sleep** card or the **Control** tab, kept on the Pi). Its program and its
memory stay. The Pi wakes it first for whatever needs it: Run, a program or a setting sent, a page that connects, a
calibration. Then it sends what waited, the knobs first. A running program is never put to sleep.

- **The ESCs hear no pulses while it sleeps** (every output line is held low), and arm again as it wakes: they may beep.
- No sensor or power readings meanwhile. The charge (mAh) is filled in from the amps before and after.
- **USB**: the ESP32-S3's own port goes away while it sleeps. To install firmware, press **Wake** and turn Auto-sleep
  off first. With a computer connected to that port it doesn't fall asleep.
- On the link: the setting line `sleep`, answered by the event `asleep` or `not sleeping: WHY`; a low level on the
  ESP32's RX wakes it (the Pi sends zeros until telemetry comes back). It also looks up by itself every 2 s.
- The Pi's command port takes `sleep`, `sleep now`, `wake` and `autosleep on|off|SECONDS`.

Both the Pi's `dfb_pi` and the ESP32's firmware have to be new enough; the Sleep card says which isn't.

## Two computers: the Pi's program

A project can have a second program, `pi(st, s, knobs, dt)`, which the Pi runs (`runner/pi/pi_rt.h`, the same
`rt_core.c` as the ESP32's, with `R.pi = 1`). It flies nothing itself: it sets knobs of the flight controller's
program. **+ the Pi's program** in the IDE's file list adds one; deleting it takes it away.
The file list groups the functions by the computer that runs them: what `tick` calls under **ESP32**, what `pi`
calls under **Pi**, one both call under **ESP32 + Pi** (each gets its own copy, with its own memory), and **Not called**.
The tag beside the open function's name says the same.
The Pi keeps it as the ESP32 keeps its own: `pi-program.bin` in dfb_pi's folder (the suite's `design/`; `--keep-pi
FILE` elsewhere, `-` not at all), written when one loads, removed when a project without `pi` is sent, loaded at
start, panicked until Run.

The panel says which knobs it sets and what it shows:

```json
{
  "knobs": [
    { "name": "throttle", "kind": "slider", "min": 0, "max": 1, "value": 0 },
    { "name": "leanRoll", "from": "pi", "min": -0.3, "max": 0.3, "value": 0 },
    { "name": "leanPitch", "from": "pi", "min": -0.3, "max": 0.3, "value": 0 }
  ],
  "show": ["armed", "roll", "pitch"],
  "pi": { "show": ["holdState", "forwardM", "leftM"], "hz": 100 }
}
```

- A knob `"from": "pi"` is a readout in the IDE, not a slider. `tick` reads it as any knob. Its `value` is what the
  flight controller gets while the Pi's program isn't running (before Run, panicked, stopped, or none loaded).
- `pi` returns `{ out, show, panic }`: `out` lists the values of the `from: "pi"` knobs in the panel's order (each
  kept within its min and max); `show` names `pi.show`; `panic: 1` panics the Pi's program **and** the flight
  controller ("panic: the Pi's program asked").
- `pi.hz`: how often it runs (1 to 500, 100 if left out).
- **Its `s`**: `t`, `linkAge` (the IDE's knobs), `panic` (its own); `flow` (optional: `rate[2]`, `range`,
  `quality`, `offset[3]`, `age`, `fresh`), the camera's flow as `tick` gets it; `range` (optional), the
  rangefinder; `fc`: `age` (of its telemetry), `panic`, `running`, `gyro[3]`, `acc[3]` and `show` (the flight
  controller's `show` values by name). This is what lets it close a loop around `tick`: the example
  `defaults/programs/position-hold-pi.json` holds position on the flow on the Pi and leans the drone through two knobs.
  It also holds its heading on the gyro alone (no compass: `yaw` shows how far it has turned since Start hover)
  and tunes its own roll and pitch gains in flight (**Auto-tune**): see [autotune.md](autotune.md). It flies by
  commands too (turn, forward/back, sideways, each replaceable on its own): see [fly-commands.md](fly-commands.md).
  Also `zoom` (optional: how fast the camera's picture grows, 1/s), `fix` (optional: `x`, `y`, `z`, `sure`) and `tile`
  (optional: `x`, `y`, `z`), from a base's `space` commands ([flight-program.md](flight-program.md#what-the-ground-adds)), for
  one step each. A program that reads one of the three needs a `dfb_pi` from 2026-12-16; an older one refuses it.
  And `near` (null without a base that maps): what is around it by [the live map](map-navigation.md#the-live-map), from
  2026-12-24 on: `age`, `free[16]` and `solid[16]` (how far it can go in each direction, the first ahead, on to the left), `nearest`,
  `nearF`, `nearL`, `body`, `way`, `goF`, `goL`, `left`, `look` (`runner/nav/near_core.h`).
- Limits: 8192 floats of memory, 32768 words of code, a 256 KB image (`RT_PI_*` in `js/rt-program.js`, `LAB_IMG_MAX` in
  `runner/pi/lab_tap.h`: room for the most code, ~4.5 bytes a word, with its self-test). A `dfb_pi` from before
  2026-12-16 takes 128 KB and 16384 words, from before 2026-12-10 64 KB, from before 2026-12-05 40 KB; it says which in its hello reply, and the FC lab and LiftLab
  send nothing bigger (deploy the Pi). It sets up to 32 knobs (`RT_PI_OUT_MAX`). Up to 16, its `out` is a list of 16, as
  `tick`'s, and any `dfb_pi` runs it. Over 16, its `out` is a list of 32. Only a `dfb_pi` built with room for it
  (`runner/pi/build.sh`, `-DRT_OUT_CAP=32`, from 2026-12-09) takes that; an older one refuses it ("its layout isn't
  one this Pi reads"). The ESP32's runtime keeps room for 16 outputs.

**On the drone**, the IDE sends the Pi's program after the ESP32's has started: `'g'` with target 1 on the lab port
(`lab_tap.h`), the image, then its layout (f32 hz, u32 the panel's knob count, u32 n, then n of u32 knob index, f32
value while not running, f32 lo, f32 hi; with a cover then f32 seconds (0: no limit), u32 which show value, u32 its values as bits,
u32 m, then m of u32 knob index, f32 its value let go; with the ESP32's `cover` then u32: which show value << 24, its values as bits). `'g'` 1 with total 0 unloads it. `dfb_pi` then puts its values into every
knob frame on its way to the ESP32 (`RN_LINK_RT_IN`): the IDE's as they come, and its own between them at its rate
while the IDE's knobs are fresh (0.15 s): the IDE stays the link watch, and the ESP32 doesn't change.

**Flying on without the page.** Quiet Wi-Fi or a closed tab shouldn't drop a flying drone. A program that can look
after itself says when it flies, in the panel:
`"pi": { "show": ["phase", …], "cover": { "show": "phase", "is": [4, 5, 6] } }`. While that value is one
of `is`, the Pi goes on sending frames when the IDE's stop, for as long as that lasts, or for `"seconds"` at most (up to
120). After 0.3 s it lets go what was in the person's hand: the sticks that spring back go to their middle, the buttons up,
the motor test off; switches, settings and the throttle stay. The program sees `s.linkAge` grow, and should hold. When it
no longer flies, both link watches are back, and everything stops. Without a `cover` a quiet link panics both. A
`dfb_pi` from before 2026-12-10 doesn't know it: the page warns at Send.

A page that connects while it flies (another sender: each connection has its own port) doesn't change a knob by
connecting. The Pi keeps each as the drone has it until the page sends that same value, or another than it sent first
(the person moved it). Meanwhile it sends `LAB_PI_KNOBS` 0xA7 (every knob, floats) five times a second, and the page
takes them over. LiftLab sends no knobs before the telemetry has told it which program runs.

The IDE's Run,
Stop, panic and restart apply to both programs; with the argument `PI_RT_ONLY` (2) a command is for the Pi's program
alone. It reports as lab records `LAB_PI_TEL` 0xA4 (its `rt_tel`), `LAB_PI_LOG` 0xA5 (its `log` lines: "pi · …" in
the console) and `LAB_PI_WHY` 0xA6 (its state, the IDE's "the Pi's program" line).

**On the bench and in LiftLab's simulator** it runs beside `tick` the same way (`js/fc-bench.js`, `js/software.js`),
before each step of the flight controller, with the simulated camera's flow. A button pressed in the simulator stays
down until the Pi's program has run once, for both programs, so a Pi running at 100 Hz doesn't miss it. On the drone,
a press lasts 150 ms of knob frames.

Tests: `tools/test_rt_program.js` (its layout and sizes), `runner/fc/test_rt.c` (the C runtime with `pi`),
`tools/test_position_hold_pi.js` (the example on the bench), `runner/pi/test_rt_lab.c` (`dfb_pi` with the Pi's
program behind a fake ESP32: its frames reach the ESP32, ≥ 50 a second, its panic, Pi-only commands, unload).

## In LiftLab's simulator

A design flies the same program as the drone: **Computers → FC lab** opens the FC lab ([fc-lab.md](fc-lab.md)) over
the page on the design's program, and **Save changes to the design** makes the project the design's software
(`cfg.software`, saved with the design, in fleets and presets, with Undo). The simulator runs it through the same C
(`rt_core.c`, built into `board.wasm` by `runner/fc/build_wasm.sh`) on the flight controller's board, at its core
rate; the lab's **Simulator** target watches and drives it as it would the drone. A design saved before programs takes
LiftLab's flight program.

**Every preset ships a starter** (`designStarter` in `js/software.js`, from `rtStarterFor` in `js/rt-program.js`):
`tick` and `armDisarm`, an Arm switch and four sliders (throttle, roll, pitch, yaw), and a mixer in the constants
worked out from the design: for each motor, in the order the outputs are wired, its share of the throttle (`lift`:
how far it points up) and of roll right, pitch forward and yaw right (the torque it gives about each axis from where
it sits and which way it pushes, for yaw also its drag by its spin; each column scaled so the biggest is 1), its stop
output (the ESC's stop pulse, else its minimum), its run (`outLo`, `outHi`), and the servos' centre. Nothing in it
holds the drone level: it lifts, and tips over. That is the person's to write. A brushed motor's outputs are its
duty, a servo is held straight. `tools/test_starter_program.js` checks it for a quad, a hexacopter, a tricopter, a
brushed quad, a toy quad with a stop pulse and a helicopter.

**A robot with no propeller** (an arm, a walker) gets a starter too (`rtStarterMoves`): a slider for each joint's
servo, sent straight to it, named after the part. While nobody has edited it, it follows the design: a servo added,
renamed or taken out gives it another (`rtStarterUntouched`: the panel's `starter` is its own hash). A design with no
program yet gets the one its motors need as soon as it has any. `out.zero` and `out.unit` in the panel's `design`
are what each output sends for 0 and for one unit more (a servo: its middle pulse, and a degree's).

**The pilot's sticks**: a panel slider with `"stick": "throttle" | "roll" | "pitch" | "yaw" | "climb"` is moved by
LiftLab's flight keys and pads (`pilotSticks` in `js/pilot.js`). Climb and Descend move the throttle (half its range
a second, and it stays). The others spring back to the middle and reach as far as the flying level lets them
(Gentle 35 %, Normal 65 %, Sport all). `climb` is a climb rate: Climb and Descend too, but springing back, for a
program that holds its own height. A slider moved by hand keeps its value until a key moves it.

**The pilot's switches and buttons**: a knob with `"pilot": "arm" | "fly"` (a switch) or `"hold" | "home"` (a
button) is what the drone card's Arm and Take off, and LiftLab's Hold (Space) and Home (H), do. This holds in the
simulator and on the drone over the drone link (`rtPilotKnob` in `js/software.js`). Without an arm or fly knob, those
buttons can't fly the program. Without a home knob, Home flies the simulated drone back over where it started by
moving the program's own sticks (`flyHome` in `js/fly-to.js`). A role
is on one knob at most. The card's Arm runs a program that is loaded but not running. `defaults/programs/flight-pi.json`
uses all of them but Home: see [flight-program.md](flight-program.md).

**Controls that must be answered**: `"ack": true` on a switch, a button or a slider (arm and fly always have it). From
the press until the program answers, the control shows a ring; then a tick, or a cross and why under it. The same in
the Control and Tuning tabs, on the drone card and in the FC lab (`js/drone-press.js`, `js/ack-ui.js`), in the
simulator and on the drone. The program answers with a log line that names the control by its name or label
(`log('position hold on')`), or `log('NAME refused: why')`. A drone that doesn't get the press, or a program that
says nothing within 3 s (longer on a slow link), is an error too: "it didn't reach the drone", "no answer from the
program". A switch that failed goes back off, so it can't act later, unless it is a setting (`"keep": true`). On the
drone a button, with ack or not, stays pressed until the telemetry shows that its program took it, and is one press to
the program; Run and Stop are sent again until the telemetry shows them.

**Values to keep**: a program's `log` line with a label ending "put these into the constants: NAME", then a value,
then more "NAME" labels and values, asks LiftLab to keep those values (`rtKeepConstants` in `js/software.js`). They go
into the drone's FC lab project's constants. On the real drone, LiftLab also sends the program the drone runs back to
it at once with them (`dlSendProgram` in `js/drone-link.js`, the Pi's part after it). The ESP32 keeps it in flash,
so they last through restarts. In the simulator, Save changes to the design keeps them. The flight program uses this
for its calibration (`levelZ`, `levelX`).

A send is done when the ESP32 says it swapped, or when its telemetry names the new program (the words are single
Wi-Fi datagrams and can be lost). This holds for the FC lab's Send as well.

**Stop and panic** (`rtSafeKnobs` in `js/rt-program.js`, on the drone and in the FC lab): the switches go off, the
throttle stick and the motor test's knobs go down, the other sticks to the middle; the other sliders (gains,
settings) stay where the person put them. A switch that is a setting, not a way to arm or drive the motors, says
`"keep": true` and Stop leaves it too. A slider that drives the motors by itself (a manual throttle) says `"keep": false`:
Stop puts it back to its `value`, and it has no Save. A new program or a new connection
starts every knob from the panel's `value`.

**Saved or Save** (beside each knob in the Tuning and Control tabs, `knobKeepMark` in `js/program-tuning.js`, and in the
FC lab's Panel card, `keepMark` in `js/fc-ide.js`; which knobs have one: `rtKnobKeepable` in `js/rt-program.js`): ✓ Saved
while the knob stands where the program starts it, Save once it has moved. Save makes that one knob's place where the
program starts it, in the design (and in the drone's copy, whose image doesn't change: nothing is sent). The sliders and
the switches marked `keep` have one; the sticks, the motor test, buttons and switches that start off every time (Arm,
Take off) don't. In the FC lab, Save saves the lab's own slider or switch: in the design and the drone's copy inside
LiftLab (`liftlabLab.saveKnob`), in the project and the drone's or the bench's copy on its own.

**Stop motors** is in LiftLab's header, beside Console, on every screen (`hdrStop` in `js/software-ui.js`): the drone while
it's connected, else the simulator, and what the FC lab runs when it's open; it's lit while the motors may turn. Inside
LiftLab the FC lab has no Stop of its own; Esc there still stops them.

**What LiftLab shows of it** (`js/flight-views.js`, the old FC lab page's pictures):

- **Flight readouts → Motor test**: hold a motor's button (or All) and it spins at the test throttle, disarmed only. On a
  robot that drives they are its wheels' motors; one with neither a propeller nor a wheel has no such card.
  With **Keep running** on, a press starts it and the next press stops it; one motor or All at a time, the throttle
  slider works meanwhile. It stops by itself on Esc, Stop, Arm, a new program, a program that stops or refuses it, and
  (the Pi's doing, after half a second) when the link to the page goes.
  With a program it goes through the program's own knobs, as it would on the drone: a slider marked
  `"test": "motor"` (1 the first motor, one past the last all of them) and one marked `"test": "throttle"`. The
  starter has them and spins only while disarmed. A design without a program uses the old core's motor test.
- **Flight readouts → Sensors & motors**: the FC lab's charts in groups (Attitude & IMU: the true attitude, the
  gyro and accelerometer in the IMU's own axes, as `tick` gets them, or, when the panel names the program's filtered
  gyro (`filtered`, below), the gyro raw (faint) beside it, both in the drone's axes; Motors & power: each motor's command and the
  throttle stick, voltage and available current readings for both packs; Height; Your program: what `tick` shows), over 5, 10 or 30 s, with a crosshair
  on every chart, legend keys to hide a trace, and each chart's scale Auto or Fixed. They replace the old Traces.
- **Ground → Telemetry → Airframe**: the design from above, each motor where it sits from the centre of mass, which
  way it spins, the IMU, a scale, the mass, span and the share of full thrust a hover needs.

- **What it gets** (`js/software.js`, `runtimeStep`): the IMU wired to the flight controller in its chip's axes, as
  the ESP32 reads it; the barometer and magnetometer when the design has them; the downward camera's flow as the
  Pi relays it (turned to the drone's forward and left, its range, quality and the time it was taken); the battery.
- **Its outputs** (`runtimeChannels`): the motors wired to the flight controller, then its servos, in that order, as
  `hw_outputs_raw` lays them out on the drone. Their safe pulse is the ESC's stop pulse (its minimum if it has none).
- **The ESCs behave as real ones**: each starts only after 1 s of pulses at or below its minimum +25 µs, and stops
  again without pulses. A program that throttles up sooner leaves its motors still, and the Flight readouts say so.
- **Its panel** is in two tabs. **Control**, on the right (`js/software-ui.js`): the state as the IDE says it (Ready, Running,
  Halted, Error), Run, Stop, the knobs you fly with, and under **What it says** `show` and the last log lines. **Tuning**, on
  the left (`js/program-tuning.js`): the gains, filters and limits by tag, and the constants. A slider works at once, in
  flight too, and the **Save** beside it makes where it stands the value the program starts with. A constant is part of the program:
  **Save** puts it in the design and starts the simulator again; on the drone, **Save and send**, with Arm off. Run needs the knobs, as on the drone: press it
  once the program has run a moment.
- **Failures say what happened**: a program that doesn't compile or is too big for the ESP32 (`Error`, file and line),
  an output that isn't a number (`Error: stopped: …`, the motors stop), a crash as the simulator shows it.
- The readouts show the true attitude; the program keeps its own and shows what it likes.

Checked in the browser with a small stabiliser (tick, attitude, armDisarm): it arms, lifts to 1 m with a
pilot on the throttle, holds level within 1.5° and its heading. Its yaw sign has to match the design's motor
spins: wrong, the yaw runs away, as it would on the drone.

### The drone from LiftLab: one link

**Connect to drone** (top right) (`js/drone-link.js`) is the one connection to the real drone: a
WebSocket to `wifi_bridge.py`'s `/lab` on this computer (`python3 runner/ground/wifi_bridge.py --drone PI`; the
dialog shows the line), which relays dfb_pi's lab port on the Pi, which talks to the ESP32's runtime. While it's up:

Flight logs (Flight → Flight log) come down the same link: [flight-log.md](flight-log.md).

- the simulation pauses and the 3D view follows the real drone (below), and the **Control** and **Tuning** tabs are the drone's ("On the drone"): its state, Run, Stop, the
  knobs, what `tick` shows, its log lines. The program goes to the drone from the FC lab (the **FC lab** view tab at
  the top, then **Send changes to the drone**: the ESP32's program, then the Pi's or none). It starts the knobs safe: the switches off, the throttle and the motor test down, the rest (the
  gains) at the panel's start values;
- the flight keys and pads move the stick sliders, the **motor test** spins the drone's motors through the program's
  test knobs, the **Sensors & motors** charts show the drone's measurements, and **Ground → Telemetry** contains the
  artificial horizon: LiftLab's own attitude from the drone's IMU (the design's IMU mounting turns the chip's axes to
  the drone's; the gyro carries it, the accelerometer levels it), or the program's own when its panel names it
  (`attitude: { roll, pitch, units }`). The program's own is the better one: the drone flies on it, from a
  thousand samples a second, where LiftLab gets a few, with gaps. Without it, LiftLab reckons it from the IMU
  itself: the heading is the gyro summed from when it connected, and while the drone stands still with its motors
  stopped it learns the gyro's offset, so the heading stays. The Gyro chart shows the readings as they come, offset
  and all. Click the live battery tile to open the **Motors & power** charts.
- **Ground → Telemetry** also shows what the drone aims for, in purple beside the measured: on the **Flight** gauge the
  lean and the height its program asks for, and on **Position** (shown when the program holds a place) the spot it
  holds, seen from above and turned with the drone (its nose up): where it thinks it is, the last 10 s of its way, and
  an arrow to where its speed takes it in 2 s. The simulator and a replayed log fill the same gauges;
- **Esc**, anywhere on the page, stops it (the runtime's panic; the switches off, the throttle down);
- the **FC lab**'s Drone target goes through the same link (`liftlabLab.drone`): no Connect of its own there. Its
  knobs come into LiftLab's and go out with them, so there is one heartbeat; its uploads, Stop, Run, traces and
  settings lines go to the drone as they are, and what the drone says reaches both.

**The 3D view follows the real drone** (`js/drone-follow.js`) while connected and not simulating: its attitude, height and
motors as reported, and its place from its own speed estimate (`speedFwd`, `speedLeft`), or from how its offset from the
spot changes when the program shows no speed. It shows what the drone believes, not where it is: with a wrong speed
estimate the view is wrong the same way. The purple marker is the spot it holds. **Reset** puts it back at the start. Run
(the simulator beside the link) and Disconnect give the simulated drone back as it was.

**What the gauges read.** They take the program's shown values by these names (`RT_GOALS` in `js/rt-program.js`), the ESP32's
or the Pi's: `holdState` (0 off, 1 waiting, 2 holding, 3 lost, 4 the camera is turned from where the design has it), `forwardM` and `leftM` (the drone minus its spot, in the
drone's axes, m), `speedFwd` and `speedLeft` (m/s), `rollGoal` and `pitchGoal` (°, the lean asked for), `height` and
`heightGoal` (m), `heading` and `headingGoal` (°, + right), `moveFwd` and `moveRight` (m/s, the spot itself moving),
`flowQuality` and `flowRange`; `mapX`, `mapY`, `aboveStart`, `floorAt`, `floorNear` and `floorSeen` (where it has itself and the floor, m:
[the space around it](flight-program.md#the-space-around-it)). With those the 3D view takes its place from them, not from the speed.
Whatever a program doesn't show, the gauge leaves out; with no `rollGoal` it takes the Pi's `leanRoll` and `leanPitch`
while holding. A program that uses other names says so in its panel: `"goals": { "roll": "myRoll", "pitch": "myPitch" }`.

The knobs go from this page twenty times a second; they are the runtime's heartbeat, so a closed page or link panics
it within `rt_hb` (unless a Pi program covers: Two computers, above). A worker keeps their time (`js/bg-timer.js`), and the hello's, so a hidden tab or another app in
front doesn't: the browser slows only the page's own timers. The runtime's telemetry doesn't say which
program it runs, so the page remembers the one last sent from here or from the FC lab (`fcide.sent` in the browser)
and says whether it is the design's. Checked against `runner/pi/test_rt_lab --serve` (a fake ESP32 runtime behind
dfb_pi) through `wifi_bridge.py`: connect, send the design's starter, Run, arm, the throttle and roll keys, Esc, the
motor test (one motor, all), the charts and airframe, the FC lab's arm, stop and its own upload.

### Telemetry and bandwidth

Ground and Flight read the same telemetry snapshots. The simulator and the drone link publish the fields they have through `js/telemetry.js`. The current source and the age of its last
sample appear in both views. The runtime sends the IMU readings, battery voltage, barometer and range when
available, motor outputs, and the program's `show` values. Ground's horizon and Flight's attitude chart use `show`
fields `roll` and `pitch` in degrees, plus `yaw` when the program supplies it. With different field names or units,
add `"attitude": {"roll":"bank", "pitch":"nose", "yaw":"heading", "units":"rad"}` to the panel and list those
fields in `show`. Yaw is optional (`null`: the heading is LiftLab's own). `"when": {"show":"cal", "is":2}` uses them only
while that value is so (the program is calibrated, say), and LiftLab's own otherwise. For power measurements LiftLab reads the Pi's `power` reply, which labels
each monitored battery by its configured role.

Each link in **Ground → Links** can cap the rate of ESP32 and Pi snapshots and omit program logs and files
([drone-link.md](drone-link.md)). The Pi applies the preferences before anything is sent. Commands, heartbeat,
events and requested traces keep their existing paths. The cap applies to each of the two snapshot
streams. Older Pi builds use the default stream. The WebSocket bridge forwards the preferences as it
forwards the other lab datagrams.

**Control → Telemetry** chooses which values come at all: the ESP32's sensors in groups (IMU, compass, barometer,
rangefinder, battery), its outputs, each value `tick` shows, and the Pi program's sensors, the knobs it sets and each
value it shows. A change goes to the drone at once (the page's hello, `'h' 2` with a mask for each part,
`runner/pi/lab_tap.h`); **Save** makes it the design's (`computers().ground.telemetry.off`, the names left out), which
the link starts with when it connects. The Pi sends a record with values left out as `LAB_TEL_KEPT` (`LAB_PI_TEL_KEPT`
for its program's): the header, the masks in 16-bit halves (words a radio link that rounds floats leaves alone), the
values kept. The page makes it whole again before anything reads it (`js/telemetry-keep.js`), the values left out
NaN, so the charts and readouts show a gap or a dash. The flight log on the Pi keeps every value. The card says how
many values a moment are chosen and how many bytes a second come, and warns when the attitude or the outputs are left
out. An older Pi (its `'i'` without flag 128) gets the old hello and sends everything.

The program's own filtered readings go beside the raw ones in the charts when its panel names them:
`"filtered": {"gyro": {"x":"gx", "y":"gy", "z":"gz", "units":"rad"}, "height":"height", "when": {"show":"cal", "is":2}}`.
`gyro` is its turn rates in the drone's axes (the Gyro chart then shows the raw gyro turned by the IMU's mounting
into the same axes, faint, under them), `height` its height estimate (beside the barometer and rangefinder), and
`when` as for `attitude`. The flight program names `st.w`, after the notch and the two low-passes at `gyroHz`. The Gyro chart's **Raw · Filtered · Both** picks what it
draws; a change to a filter knob (the panel's `filter` roles) marks the chart at that moment with its new value.

