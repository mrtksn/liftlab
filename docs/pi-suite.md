# LiftLab on the drone's Raspberry Pi

Everything the drone runs on its Pi lives in one folder, `~/liftlab`, with a control panel, `liftlab`, that you reach
over SSH. The source is `runner/pi/suite/`.

```
~/liftlab/
  liftlab          the control panel and its commands (also /usr/local/bin/liftlab)
  liftlab.conf     the programs it runs (one [section] each)
  bin/dfb_pi       the drone's companion program
  design/          this design's files from LiftLab (drone.dnc, drone.dfa, drone.dlc; autotune writes drone.dft)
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
source and build on the Pi: LiftLab's install guide for the Pi (Computers → the Pi → Install / export…) has the
commands, and the one line that makes this design's `dfb_pi` the **flight** program:

```sh
liftlab add flight --workdir design --boot yes --probe "dfb_pi 14560" --command 'bin/dfb_pi --nav drone.dnc ...'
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
  health: for `dfb_pi`, what it says itself (the flight controller's state, the pilot's link and its quality, the sticks
  in angle mode);
- the problems now, and the selected program's last log lines.

Keys: ↑↓ (or `j` `k`) a program · `s` start · `x` stop · `r` restart · `b` start at boot or not · `l` its whole log · `c` control
the drone (below) · `:` a command to `dfb_pi` · `a` write
`liftlab.conf` to systemd · `R` reboot · `P` power off · `q` quit.

## Controlling the drone from the panel

`c` on the **flight** program (any program whose probe is `dfb_pi PORT`) opens its control screen: the sticks from
the keyboard, sent to `dfb_pi` 20 times a second as a radio's would be, and what the ESP32 says back: its state, its
attitude, height and vertical speed, each motor's throttle. It's for testing on the bench, without LiftLab's page or a
radio; it needs angle mode (`dfb_pi --no-navigation`), and a radio's pilot, when one is connected, wins.

| | |
|---|---|
| `space` | disarm; to arm, twice within 2 s, with the throttle at the bottom (the flight controller's rule) |
| `w` `s` (`W` `S`) | throttle ±0.05 (±0.01); `0` the bottom, `h` the middle, which holds the height |
| ← → ↑ ↓, `a` `d` | roll, pitch, yaw ±0.1; `c` centres them. The sticks stay where the keys put them (a terminal says when a key is pressed, not when it's let go) |
| `1`…`9` | a motor test, disarmed: that motor at the flight core's idle for 3 s, then it stops by itself. `Enter` keeps it spinning, and so does changing its throttle (`t` `g` or `w` `s` ±0.05, `W` `S` ±0.01, `0` back to idle), for tests that take longer. Another motor's key starts that one too, beside it (several at once); the throttle keys go to the last one started, or the one picked with its key. Its key again stops it; `m` or `space` stops them all |
| `x` | all stop: disarmed, sticks centred, throttle at the bottom |
| `!` | safety off (twice: no level check when arming, no crash cut-off; for bench work with the sensor out) / on |
| `L` | level: as it sits now is level (disarmed, still; until a reboot). See [hardware-wiring.md](hardware-wiring.md#which-way-is-level) |
| `:` | any text command to `dfb_pi` (also on the main screen), its answer in the bottom line |
| `q` | leave: the sticks stop. On the ground it disarms first; in the air the ESP32's failsafe lands it (as when a radio is lost) |

Only `q` leaves (not Esc: half an arrow key mustn't stop the sticks). If the panel or the SSH connection dies, the
sticks stop within half a second and the failsafe takes over the same way.

Underneath, these are `dfb_pi` text commands on its UDP port, which a script can send too:

```sh
liftlab send flight status
liftlab send flight sticks 1 0          # arm on, throttle 0 (good for half a second: send it again to keep it)
liftlab send flight motor 2 0.1         # motor 2 alone at 0.1, disarmed
liftlab send flight motors idle 0 0.2   # motors 1 and 3 at once: 1 at the idle, 3 at 0.2 (0: still)
liftlab send flight sticks off
```

The screen also shows what the ESP32 said last (why it won't arm, for one), and **SAFETY OFF** while it is.
`safety on|off`, `level`, `level none`, `imucal` (one pose for Tune → Sensor calibration) and `esp32 LINE` (any settings line: `show`, `level=boot`, `save` ...) go to the
ESP32 the same way; its answer shows in `status` and the log.

The same text commands come up the radio from LiftLab's drone card (its buttons and its command line: `RC_CMD_TEXT`,
in turn with the ground station's other commands, sent again until taken): `dfb_pi` answers each down the radio as
messages, and for 5 s after one passes on what the ESP32 says. Its log shows each (`radio text: …`). A command
module on a computer sends one with `drone LINE` (`runner/ground/dfb_ground`).

`level` takes `level R,P[,Y]` and `level yaw Y` too (a trim until a reboot: [hardware-wiring.md](hardware-wiring.md#which-way-is-level)).

### The design's files, over the radio

LiftLab's drone card has **Upload design**: the design's files go up the radio into `~/liftlab/design` (`dfb_pi`'s
working folder), and from there to the ESP32. Underneath, these are `dfb_pi` text commands too (from the radio, its UDP
port or its standard input):

| | |
|---|---|
| `file NAME SIZE CRC`, `fd OFFSET DATA`, `file end` | a file (`runner/fc/file_rx.h`): its name (no folders), size and CRC-32 in hex; then its pieces, base64, 36 bytes each at their offsets, in any order; then `file end` writes it (the one before stays as `NAME.old`), or lists the pieces that didn't come, to send again. If the same file is here already, the first line says so and nothing need come |
| `wiring [NAME]` | the settings lines in `NAME` (`wiring.txt`) to the ESP32, then `save`; it uses them after `esp32 reboot`. `link_uart=` and `baud=` stay as they are: they carry this link, so a wrong one would cut the drone off (change those by USB). Its answer to each line isn't sent down, only what it refused and `saved` |
| `airframe [NAME]` | the airframe in `NAME` (`--airframe`'s, or `drone.dfa`) to the ESP32, checked here first; it checks it against its wiring, keeps it in its flash and says `airframe loaded and saved` |
| `restart` | `dfb_pi` stops, and its service starts it again a couple of seconds later with this folder's files (`drone.dnc`, `drone.dlc`) |

`wiring`, `airframe` and `restart` need the drone disarmed. The card sends them in that order, with `esp32 reboot`
between the wiring and the airframe (an airframe with more motors than the old wiring has outputs is refused until
then); it leaves `restart` to you.

The other way, the card's **Compare** reads what the drone has and lists what differs from the design: the ESP32's
settings (a row each; the ones the design keeps, such as pins, ESC pulses, level, the IMU's calibration and the sensors'
drivers, can be taken into the design with **Take**) and the Pi's design files (an airframe that differs is read: its
mass, inertia, IMU mount and each motor's effect). It only reads; these do it, and change nothing but `esp32.txt`:

| | |
|---|---|
| `readout` | asks the ESP32 for `show` and keeps its whole answer (the radio's messages hold only its start) as `esp32.txt` here, then says `readout: esp32.txt SIZE CRC` |
| `fget NAME [OFFSET [COUNT]]` | a file of this folder down the radio: with no offset its size and CRC-32 (`fget NAME: SIZE CRC`); with one, `COUNT` pieces (1 to 3) from there, each one message `fg:OFFSET:DATA` (base64, 33 bytes; `runner/fc/file_rx.h`). The reader asks again for the ones that didn't come |

`sticks ARM THROTTLE [ROLL PITCH YAW]` (arm 0/1, throttle 0..1, the rest −1..1, yaw as the flight controller's: negative
turns right), `motor N THROTTLE` (N from 1 in the airframe's order; `--airframe` lets `dfb_pi` check it), `motor off`.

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

## Programs and monitoring

Each `[section]` of `liftlab.conf` (see `liftlab.conf.example`) is a systemd service, `liftlab-NAME`: started at
boot when `boot = yes`, started again when it stops (`restart`). `conflicts` names programs that can't run beside it:
the bench panel and `dfb_pi` both need the serial port, so starting one stops the other.

The **monitor** program (`liftlab watch`, at boot) checks every 10 s and writes each change to the journal: an
under-voltage, a program that stopped, the flight controller not heard, Wi-Fi getting weak, and when each clears.
`liftlab logs monitor` shows what happened, after a flight too.

The **flow** program (`dfb_flow`, not at boot; commented out in `liftlab.conf.example`) is the downward camera's
optical flow. It reads the camera raw (V4L2, no ISP or libcamera: a Pi Zero can't spare the CPU), 30 frames a second,
a 256 px patch from the middle binned to 64 px, and sends one `flow ...` reading a frame to `dfb_pi`'s command port,
which keeps them (`liftlab send flight flow`: how many, how good, the latest). Run it niced (`nice -n 10`) so the
flight program comes first. Before the readings mean anything, calibrate the lens against the gyro: motors off,
`liftlab send flight flowcal start`, rock the drone by hand (roll and pitch, the camera over one spot of a textured
floor, in good light) for about 40 s, then `liftlab send flight flowcal`: it gives `dfb_flow`'s `--rad-px`, whether
the picture is mirrored (`--mirror`), how the camera is turned against the body, and the camera's delay against the
gyro.

With `--frames 14682` it also serves every tenth frame (`--frames-every`) as a small balanced colour picture, 320 × 240,
to a reader on the Pi's own port 14682 (`runner/pi/frame_out.h`); `dfb_pi` sends each ToF reading to port 14683 and its
flight telemetry to 14681. Room Survey records walks through these (Device and recording → Camera: the drone's
downward camera; `survey/pi_drone_camera.py`), so nothing on the drone stops for a survey. Nothing is made while no one
reads; a reader costs about 15 % of a Pi Zero (compressing three pictures a second).

With a downward rangefinder beside the camera (`dfb_pi --range tof250:/dev/i2c-1:0x52`, a TOF250 on the Pi's I²C),
the navigation takes both as its optical-flow reference: the flow for the speed over the ground, the rangefinder for
the height above it. Its estimate fuses the height: near the ground the rangefinder leads and the barometer's offset is
learned from it; above the rangefinder's reach (2.5 m) the barometer carries on from that offset, and the flow is
scaled by the fused height. `liftlab send flight height` shows the three side by side.

One flight program flies it both ways (`dfb_pi` without `--no-navigation`, the design's Navigation task on the Pi with
the **Optical flow** part on it, Pi camera driver, mounted as `flowcal` found). Whenever the navigation knows where it
is (the flow's speed, or a GPS, in the last 0.3 s) it holds its position: the sticks move it, the fly switch takes off
and lands, hold and home as ever. When it doesn't (too dark, a plain floor, the camera stopped) it hands the drone to
the sticks as in angle mode: they lean it and turn it, the throttle's middle holds the height on the barometer. With
the position back for a second it takes over again where the drone is (in the air, only while the fly switch is on:
with it off it would land it). Each handover is said (`position lost: the sticks fly it`, `position hold: holding
here`), in the log and down the radio. The motor and rope tests take the sticks' way while they run, disarmed.

Each take-off is from home: on the ground the navigation lets its home go (between fixes the estimate drifts, metres a
minute, while it sits there), and takes it again where the drone stands as it lifts off. A home from a GPS fix stays.
`--takeoff-height H` sets how high a take-off climbs (the radio's fly switch, the text `takeoff`; default 1.5 m): a
flow drone flies best where its camera reads the floor best. The flight recorder (`flights/flight-*.csv` beside the
design's files, the last 30) has the flow as dfb_flow gave it (`flow_q_raw`, `flow_age`, `flow_tex`, `flow_resid`,
`flow_mean`, `flow_exp_ms`, `flow_gain`), the ESP32's power monitor (`p1_v`, `p1_a`, … each channel) and its motor commands (`m1`…, in the airframe's order) beside what the
navigation believed and asked for: where the flow gets poor (height, light, blur), and what the motors did about a lean.
On links carrying fast tuning telemetry, each navigation row also records the latest controller sample.
`cmd_alpha_x/y/z` are the requested body angular accelerations in rad/s². `mix_m1` onward are the motor
duties averaged over that same sample. Compare these with the gyro rates `wx/wy/wz` in rad/s.
`mix_fc_t_mod256` is the sample's flight-controller time in seconds, wrapping every 256 seconds.
Repeated timestamps identify a reused sample. Empty fields indicate that a matching fresh sample was unavailable.

Taking off, until it is 10 cm up, the navigation asks for no sideways acceleration (a drifting estimate would lean the
drone on its feet, and it would lift off leaning and slide), keeps its height target no more than 15 cm above the drone
and its height integral held, and asks for at most +1 m/s² up, rising 1.5 m/s² a second: on the ground the drone can't
climb, so a bigger ask only winds up (its own integral, the flight core's thrust trim) and lifts it off at full thrust
with nothing left to keep it level. Once the flight core is disarmed (a crash), a landing the navigation was making, or
a return for a lost radio, is over: down is down, even where its estimate never says so; the position counts as known
on the ground (so the radio's switches arm it as ever), and an estimate that ran off while it lay there (still over
1 m/s after a second disarmed) starts again from its references.
LiftLab's install guide (Computers → the Pi → Install) gives both programs' commands: `flight` with `--range`, and
`flow` with the camera's settings.

Starting and stopping use `sudo` (Raspberry Pi OS gives the first user it without a password); looking needs none.
