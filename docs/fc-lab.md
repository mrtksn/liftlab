# FC lab: the drone's program, written, tried and flown

The FC lab is one page, `fc-ide.html`, for the program the flight controller runs (the ESP32 runs nothing else; see
[fc-runtime.md](fc-runtime.md)). In LiftLab it opens over the whole page from **Computers → FC lab**, on the design's
own program; on its own (`fc-ide.html`, or the old address `fc-lab.html`) it keeps a project of its own.

## Where the program runs

The switch at the top picks it:

- **Simulator** (inside LiftLab): LiftLab's simulated drone, flying the design's program through the same runtime
  as the ESP32 (`rt_core.c` in `board.wasm`). The lab hears it as it would the drone: its state, telemetry, log
  lines and the Pi's program. **Save changes to the design** compiles the project and makes it the design's software
  (`cfg.software`, with LiftLab's Undo); the simulated drone starts again on the ground with it, panicked until **Run**.
- **Bench**: a drone on a rope in the page itself (`js/fc-bench.js`, from the project's bench file), with Play, Step
  loop, Step line, breakpoints and traces.
- **Drone**: the ESP32's runtime, through the Pi. **Send changes to the drone** sends the compiled image; the ESP32
  checks it, runs it a second beside the old one, and swaps it in. Once the drone has it, it is the design's program
  too (saved as **Save changes to the design** would): the design and the drone don't drift apart. The simulator,
  waiting behind the connection, starts again with it when you disconnect. LiftLab's own sends (a program's kept
  constants going back onto the drone) save the same way.

Each place keeps what it was last given, so the Save/Send button and **Discard changes** compare with that, and the
editor marks the lines that differ.

## What it shows

- **Panel**: the program's knobs (sliders, switches, buttons) as its panel file sets them; they go to where it runs
  20 times a second (on the drone they are also the runtime's heartbeat: they stop, it panics).
- **Outputs**, **Show** (what `tick` returns), **Sensors** (`s`, in the chip's axes), and the Pi's program's line.
- The dock: **Console** (the runtime's words and every `log()`), **Trace** (a loop's calls with their values),
  **Scope** (the show values; the outputs, gyro, accelerometer and battery to switch on), **Problems**.
- **Run** sends the program's outputs to the motors; **Stop** (Esc) panics every place at once: the motors at their
  stop pulse, the switches off, the sliders down.
- **The ESP32** (on Drone): its settings through the Pi: **Calibration…** (opens Tuning → Calibration), the accelerometer, the power
  monitor, the I²C scan, its settings, Save and Reboot, and any settings line. The answers come in the console.
- **Sleep** (on Drone, and the same row in LiftLab's **Control** tab): Auto-sleep, after how many seconds without a
  program, whether the ESP32 sleeps now, and Sleep now or Wake. It is the Pi's setting, not the ESP32's
  ([fc-runtime.md](fc-runtime.md#light-sleep)).

## Editing the program

The project is the program's functions (`tick`, the ones it calls, and `pi` for the Pi), its panel, its constants
and the bench file. **+ Function** adds one, and each function's ✎ and × rename or delete it (a function that others
call leaves them not compiling until they change: Problems says where). `tick` is the entry the runtime calls, so it
stays; the whole program can go from the design (Computers → Flight software → Remove the program). In LiftLab
the edits are kept as they're made; they become the design's when saved, and opening the lab after the design
changed (another design, an Undo) takes the design's program, asking first if there are edits not saved.

**Save…** keeps the program as a preset of yours, under a name, or exports it as a file. Presets stay in this browser and
are there for all your drones; saving under a name you have replaces that one. To move one to another computer, export it.

**Load…** puts another program in place of this one: a preset of yours, a file, or one of LiftLab's. The one closest to
yours is picked to start with. The window lists what is replaced, removed and kept, and nothing changes until you press
Load. *Keep my values* keeps the constants' values (calibration, ESCs, arming) and the sliders' starting values; *Keep
functions of my own* keeps the functions the new one doesn't have. Both start on for LiftLab's programs, and off for
Blank and for your own presets and files, which bring their own values. Edits in functions it replaces are lost: *Save
mine first*. The drone keeps its program until you send this one.

With a design, the program gets
that design's motor pulses and battery limit: they are one value, in both (the panel's `"design"`:
`{ "escMin": "esc.min", … , "awayVolts": "battery.low" }`), so changing either changes the other.

The defaults are a collection of files, `defaults/` ([what is in it](../defaults/README.md)): `index.json` lists the programs (`defaults/programs/ID.json`, the same
files Save exports), says which one a new project starts from, and has the functions the library and `pi` start with.
To ship another default, add its file and a line in the index. If the program in the lab never reads Arm or Take off,
the Control tab and the Problems list say so.

## The drone, through the Pi

```
fc-ide.html ──WebSocket──▶ wifi_bridge.py (this computer) ──UDP, Wi-Fi──▶ dfb_pi lab port 14562 (Pi) ──UART──▶ ESP32
```

1. Deploy `dfb_pi` (`sh tools/deploy_pi.sh pi@HOST`). The lab port is on by default (`--lab-port 14562`; `0` turns it
   off).
2. On this computer: `python3 runner/ground/wifi_bridge.py --drone HOST`.
3. In LiftLab, **Connect to drone** (top right): the lab's **Drone** target uses that connection (LiftLab's one link,
   `js/drone-link.js`; see fc-runtime.md, The drone from LiftLab). The standalone `fc-ide.html` connects by itself
   (**Drone**, then **Connect**, `ws://127.0.0.1:14571/lab`). One lab page at a time on the bridge; Room Survey has a line of its own beside it (`/map`, for Navigation).

`runner/pi/lab_tap.h` documents the protocol: hello and stream, program pieces with an upload ID, the missing-pieces
answer, and batched records (RT_TEL, RT_LOG, RT_TRACE, the ESP32's words, the Pi's program's PI_TEL, PI_LOG,
PI_WHY), and the camera's live pictures (`cam_live.h`). Inside LiftLab the simulator speaks the same records to the lab (`js/fc-lab-host.js`).

Like the command port, the lab port is unauthenticated: anyone on the drone's network can read its telemetry and send
it programs. Keep the drone on a network you trust, or start `dfb_pi` with `--lab-port 0`.

## Without a drone

`runner/pi/test_rt_lab.c` runs the real `dfb_pi` against a simulated ESP32 runtime (the same `rt_core.c`) behind a
pseudo-terminal, and checks a program's upload, its telemetry through the lab port, and the Pi's program:

```sh
node tools/test_rt_program.js /tmp/rt
cc -O2 -Irunner -Irunner/fc runner/pi/test_rt_lab.c runner/fc/rt_core.c runner/rn.c runner/rn_link.c -lm -o /tmp/test_rt_lab
(cd runner/pi && sh build.sh) && /tmp/test_rt_lab /tmp/rt/rt_test.rnp runner/pi/dfb_pi
```

## Checks

- `runner/pi/test_rt_lab.c` (in `runner/test.sh` and CI): the runtime's program through `dfb_pi`, its telemetry on
  the lab port, and the Pi's `pi()`.
- `tools/test_wifi_bridge.py`: the `/lab` path beside the pilot's page, both directions, and Room Survey's `/map` beside it.
- `node tools/test_fc_bench.js`, `test_position_hold.js`, `test_position_hold_pi.js`: the bench and the example
  programs.
