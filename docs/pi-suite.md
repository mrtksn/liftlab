# LiftLab on the drone's Raspberry Pi

Everything the drone runs on its Pi lives in one folder, `~/liftlab`, with a control panel, `liftlab`, that you reach
over SSH. The source is `runner/pi/suite/`.

```
~/liftlab/
  liftlab          the control panel and its commands (also /usr/local/bin/liftlab)
  liftlab.conf     the programs it runs (one [section] each)
  programs.conf    the programs LiftLab may start for a job (docs/jobs.md); yours to edit, an update leaves it alone
  bin/dfb_pi       the drone's companion program
  bin/dfb_link     the drone's end of the links beside Wi-Fi (docs/drone-link.md; the `link` program)
  bin/dfb_jobs     the jobs of your own that run here (docs/jobs.md; the `jobs` program)
  design/          this design's files from LiftLab (wiring.txt, drone.dnc: the flow camera's mount, links.txt)
  src/runner/      the source, for building on the Pi
  apps/bench/      the motor bench panel (tools/pi-bench), when there is one
```

## Setting it up

From your computer, in the repository's folder (with [zig](https://ziglang.org): `brew install zig`):

```sh
sh tools/deploy_pi.sh pi@raspberrypi.local
```

It builds the Pi's programs on your computer (`tools/build_pi_cross.sh`, seconds instead of minutes on a Pi Zero),
copies them with the source to `~/liftlab/src`, and runs `runner/pi/suite/install.sh` there. Without zig, copy the
source and build on the Pi: LiftLab's install guide for the Pi (Computers → the Pi → Install…) has the
commands, and the one line that makes this design's `dfb_pi` the **flight** program:

```sh
liftlab add flight --workdir design --boot yes --priority 40 --probe "dfb_pi 14560" --command 'bin/dfb_pi --nav drone.dnc ...'
```

`install.sh` also moves in an earlier setup: `~/dfb` (the design, `dfb_pi`, the source) and its `dfb.service` become
the folder and its **flight** program, `~/liftlab-bench` becomes `apps/bench` (a link stays where it was). Nothing is
deleted. It keeps ModemManager off the flight controller's serial port (a udev rule).

## The control panel

```sh
ssh -t pi@raspberrypi.local liftlab
```

A full-screen view, refreshed each second:

- the Pi: address, uptime, temperature, load, free memory, disk, Wi-Fi quality, and **power**: the Pi's own
  under-voltage and throttling flags (`vcgencmd get_throttled`), the first thing to check when a drone's computer
  misbehaves;
- each program: running or not, at boot or not, how long it has run, how often it was restarted, its memory, and its
  health: for `dfb_pi`, what it says itself (the ESP32's runtime: running, stopped, held or not heard; its step and
  loop time; the outputs; the Pi's program; the power monitor);
- the problems now, and the selected program's last log lines.

Keys: ↑↓ (or `j` `k`) a program · **Enter** its controls · `s` start · `x` stop · `r` restart · `b` start at boot or
not · `l` its whole log · `:` a command to `dfb_pi` · `a` write `liftlab.conf` to systemd · `R` reboot · `P` power
off · `q` quit.

### The drone's controls (Enter on flight)

**Enter** on a `dfb_pi` program (or `liftlab control [NAME]`) opens its control screen, live whoever drives:

- the ESP32's and the Pi program's state; attitude (the panel's `attitude`), gyro, accelerometer, height, power;
- a bar per output, its name and range from the design;
- the controls: the panel's switches, buttons and flown sliders (sticks, `keep: false`), not the tuning;
- the motor test (the panel's `test` knobs).

The header says who has the controls: **nobody**, **this screen**, or **LiftLab ADDRESS**.

| keys | |
|---|---|
| `g` | Run (the controls come here) |
| `space` | Stop: always, whoever drives |
| `Tab` `Enter` | pick a control; switch it, press it (an `arm` switch asks twice) |
| `+ -` `[ ]` | the picked slider ±2 %, ±10 % |
| `w s` `←→` `↑↓` `a d` `c` | the sticks (`throttle` or `climb`, `roll`, `pitch`, `yaw`); centre |
| `m` | motor test (props off): `1`–`9` a motor, `a` all, ↑↓ ±2 %, PgUp PgDn ±10 %, `0`, `m`/Esc ends |
| `t` | take the controls from a LiftLab page, as they stand |
| `v` | the programs' shown values |
| `q` | back (asks while armed) |

While a page drives, the screen watches a copy of its telemetry and knobs (lab port `'w' 0 1`), and its Stop still
goes. Taking the controls (`'w' 1`) starts from the page's values; the page then watches, its switches off and
throttle down, and gets them back when the screen leaves (`'w' 2`, or 3 s after the screen went quiet). A motor test
drops to 0 after 20 s without a key or without telemetry. The panel, names and ranges come from the note LiftLab
leaves on the Pi with the program (kept in `design/program-note.json`).

`dfb_pi`'s text commands on its UDP port, which a script can send too:

```sh
liftlab send flight status
liftlab send flight power          # the power monitor's channels, now
liftlab send flight autosleep 30   # the ESP32 sleeps after 30 s without a program (off; also: sleep now, wake)
liftlab send flight esp32 show     # any settings line to the ESP32: show, power, imucal, accel, scan, save, reboot
```

The ESP32's answer shows in `status` and the log. The commands of the flight stack that ran here before (`arm`,
`sticks`, `motor`, `takeoff`, `level`, `safety` …) answer "not any more".

### The design's files, over the link

LiftLab's **Upload** (Computers, at the top) sends the design's files up into `~/liftlab/design` (`dfb_pi`'s
working folder), and from there to the ESP32. Underneath, these are `dfb_pi` text commands too (from its UDP port or its standard input):

| | |
|---|---|
| `file NAME SIZE CRC`, `fd OFFSET DATA`, `file end` | a file (`runner/fc/file_rx.h`): its name (no folders), size and CRC-32 in hex; then its pieces, base64, 36 bytes each at their offsets, in any order; then `file end` writes it (the one before stays as `NAME.old`), or lists the pieces that didn't come, to send again. If the same file is here already, the first line says so and nothing need come |
| `wiring [NAME]` | the settings lines in `NAME` (`wiring.txt`) to the ESP32, then `save`; it uses them after `esp32 reboot`. `link_uart=` and `baud=` stay as they are: they carry this link, so a wrong one would cut the drone off (change those by USB). Its answer to each line isn't sent down, only what it refused and `saved` |
| `restart` | `dfb_pi` stops, and its service starts it again a couple of seconds later with this folder's files (`drone.dnc`) |

`wiring` is refused while the ESP32's program runs. The card sends the wiring, then `esp32 reboot`; it leaves
`restart` to you.

The other way, the card's **Compare** reads what the drone has and lists what differs from the design: the ESP32's
settings (a row each; the ones the design keeps, such as pins, ESC pulses, level, the IMU's calibration and the sensors'
drivers, can be taken into the design with **Take**) and the Pi's design files (an airframe that differs is read: its
mass, inertia, IMU mount and each motor's effect). It only reads; these do it, and change nothing but `esp32.txt`:

| | |
|---|---|
| `readout` | asks the ESP32 for `show` and keeps its whole answer as `esp32.txt` here, then says `readout: esp32.txt SIZE CRC` |
| `fget NAME [OFFSET [COUNT]]` | a file of this folder down: with no offset its size and CRC-32 (`fget NAME: SIZE CRC`); with one, `COUNT` pieces (1 to 3) from there, each one message `fg:OFFSET:DATA` (base64, 33 bytes; `runner/fc/file_rx.h`). The reader asks again for the ones that didn't come |

The same as commands, for scripts or a quick look:

| | |
|---|---|
| `liftlab status` (`--json`) | the panel's view, once |
| `liftlab check` | the problems only; exit status 1 if there are any |
| `liftlab start\|stop\|restart NAME\|all` | |
| `liftlab enable\|disable NAME` | start at boot or not |
| `liftlab logs NAME [-f]` | its log (`-f`: follow it) |
| `liftlab add NAME --command ... [--boot yes] [--workdir DIR] [--probe ...] [--conflicts NAME]`, `liftlab remove NAME` | |
| `liftlab apply` | after editing `liftlab.conf` by hand |
| `liftlab build` | `dfb_pi` from `src/` into `bin/` |
| `liftlab send NAME TEXT...` | a text command to a `dfb_pi` program, and its answer |

## Programs

Each `[section]` of `liftlab.conf` (see `liftlab.conf.example`) is a systemd service, `liftlab-NAME`: started at
boot when `boot = yes`, started again when it stops (`restart`), however often. `conflicts` names programs that can't run beside it:
the bench panel and `dfb_pi` both need the serial port, so starting one stops the other.

`priority` (1 to 49) puts a program before all those without one, the system's own too (real-time, `SCHED_FIFO`), the
higher first. The order on the drone: the ESP32 keeps it level and lands it by itself if the Pi goes quiet; `flight` 40;
the camera, `flow`, 30 (a desktop's sound threads have 20): it never holds the flight up, and nothing else holds the
camera up. Without one a chore of the system's made the camera's readings 80 to 220 ms late. A program with a priority
also stays in memory, and isn't the one the Pi ends when memory runs out.

While the drone's program runs, `liftlab` (the panel, the commands, `apply`, `tools/deploy_pi.sh`) stops and restarts
nothing the flight needs, nor does starting a program that conflicts with it: Stop motors first, or `--force`. The same when `dfb_pi` is on but doesn't answer. Two commands at once wait for each other.

A fault is waited out, not restarted from: `dfb_pi` waits for a serial port another program has, and after a UART that
takes nothing for 40 ms drops what waited and goes on (`status`: "the UART stalled"); `dfb_flow` waits for its camera
(a minute after power-on) and opens it again when its frames stop. Files are written beside the flight's loop, and
`file` is refused while the drone's program runs.

Nothing watches them in the background: on the Pi Zero's one core, asking systemd for their state takes about a second,
and the flow camera's readings come late meanwhile. `liftlab` and `liftlab status` look when you ask.

The **flow** program (`dfb_flow`, not at boot; commented out in `liftlab.conf.example`) is the downward camera's
optical flow. It reads the camera raw (V4L2, no ISP or libcamera: a Pi Zero can't spare the CPU), 30 frames a second,
a 256 px patch from the middle binned to 64 px, and sends one `flow ...` reading a frame to `dfb_pi`'s command port,
which keeps them (`liftlab send flight flow`: how many, how good, the latest). Before the readings mean anything, calibrate the flow against the gyro, from LiftLab:
Computers → **Calibration**, step 3 ([hardware-wiring.md](hardware-wiring.md#motors-and-optical-flow)). It puts the readings
right in `dfb_pi`, so `dfb_flow`'s `--rad-px` and `--mirror` can stay as they are.

By hand, the same fit: motors off, `liftlab send flight flowcal start R0 R1 ... R8`, rock the drone (roll and pitch,
the camera over one spot of a textured floor, in good light) for about 40 s, then `liftlab send flight flowcal`: it
gives `dfb_flow`'s `--rad-px`, whether the picture is mirrored (`--mirror`), how the camera is turned against the body,
and the camera's delay against the gyro. The nine numbers are the IMU's mount (board to body, row by row): the ESP32
sends its gyro in the board's own axes. Without them those are taken for the drone's, which is right only for a board
fitted square and the right way up: an upside-down one makes the picture look mirrored. `flowcal data` gives the fit
as numbers (`runner/pi/flow_in.h`).

With `--frames 14682` it also serves every tenth frame (`--frames-every`) as a small balanced colour picture, 320 × 240,
to a reader on the Pi's own port 14682 (`runner/pi/frame_out.h`); `dfb_pi` sends each ToF reading to port 14683 (the IMU
tap on 14681 is gone with the old flight stack). Room Survey records walks through these (Setup → Camera: the drone's
downward camera; `survey/pi_drone_camera.py`), so nothing on the drone stops for a survey. Nothing is made while no one
reads; a reader costs about 15 % of a Pi Zero (compressing three pictures a second).

**More cameras.** One more section, `[camera1]` and so on, runs one more `dfb_flow` for each, with `--camera N` (1 to 15): the number set in LiftLab
under the camera's **Pictures from**. It measures no flow. It sends small grey pictures, only while Navigation or the flight log wants them. A Pi Zero has one
ribbon socket, so a further camera there is a USB one: `--subdev none` and a `--size` it has (`v4l2-ctl --list-formats-ext`). It must give plain pictures (YUYV, UYVY,
NV12, YU12 or grey), not only MJPEG. A camera with a link of its own (a video board over Wi-Fi) needs nothing here: LiftLab takes its address.

With a downward rangefinder beside the camera (`dfb_pi --range tof250:/dev/i2c-1:0x52`, a TOF250 on the Pi's I²C),
`dfb_pi` sends both to the ESP32 (`RN_LINK_RT_FLOW`: the flow, turned to the body by the mount in `drone.dnc`, and the
height above the floor); they reach the runtime's program as its `s` inputs, and what it does with them is the
program's. `liftlab send flight height` and `flow` show them.

Holding a position on the flow is the program's work now (the FC lab's, run in the simulator and on the ESP32 alike).
The Pi can run a program of its own beside it, `pi()` (`docs/fc-runtime.md`), which `status` shows.
LiftLab's install guide (Computers → the Pi → Install) gives both programs' commands: `flight` with `--range`, and
`flow` with the camera's settings.

Starting and stopping use `sudo` (Raspberry Pi OS gives the first user it without a password); looking needs none.
