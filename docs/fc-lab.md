# FC lab: the flight controller live, and its formulas edited in flight

`fc-lab.html` is a page for working on the ESP32 flight controller itself. It shows what the flight core measures and
commands as it happens: attitude, gyro rates, the accelerometer, each motor's command, the commanded angular
acceleration, the pilot's command, battery and power. It also edits the flight core's formulas (the attitude control
law, the mixer, the estimator…) and their attitude gains, compiles them in the browser and sends them to the ESP32 while
it flies. No firmware build, no flashing and no reboot are needed.

## Why through the Pi, not USB

```
fc-lab.html ──WebSocket──▶ wifi_bridge.py (this computer) ──UDP, Wi-Fi──▶ dfb_pi lab port 14562 (Pi) ──UART 921600──▶ ESP32
```

- The ESP32 already sends the Pi everything a tuning page needs at 200 Hz (`LTEL`; `TUNE_LTEL`, which adds the commanded
  angular acceleration, at 460800 baud and faster). It also takes formula programs over that UART and loads them in
  flight. Nothing on the ESP32 changes.
- On this drone the S3's USB port doesn't carry the Pi link's frames ("programs come by the Pi's UART, not the USB
  port"), and the Pi can't be powered while USB is in. Over USB you would fly without the Pi.
- So the only new code is on the Pi (`runner/pi/lab_tap.h` in `dfb_pi`), on this computer (`/lab` in
  `runner/ground/wifi_bridge.py`), and the page.

## Use it

1. Deploy `dfb_pi` as usual (`sh tools/deploy_pi.sh pi@192.168.2.127`, then `liftlab restart flight`). The lab port is
   on by default (`--lab-port 14562`; `0` turns it off).
2. On this computer, run the bridge. It is the same one the pilot page uses, and it serves both at once:
   `python3 runner/ground/wifi_bridge.py --drone 192.168.2.127`
3. Open `fc-lab.html` (from LiftLab's site, or a local server such as `python3 -m http.server`) and press **Connect**
   (`ws://127.0.0.1:14571/lab`). `fc-lab.html?connect` connects on load.

## The page

It is laid out by what you need when:

- **The header** is always in sight: the link's hops (bridge → Pi → ESP32, and the link speed), the flight core's
  state (amber armed, red failsafe or crashed), the battery, and **Disarm** (also **Esc**). Disarm stops the motors,
  in the air too; to come down gently, use Land.
- **Left, the drone now:** the airframe from above, the attitude and height instrument, the sensors.
- **Middle, what happened:** the charts, in groups (Attitude & IMU, Motors & power, Position & height, All), over the
  last 5, 10 or 30 s.
- **Right, what to do:** the control panel and the formula workbench as tabs, the drone's log under them.

On a laptop the three columns stay, narrower; below 1180 px the drone and the controls sit side by side over the charts.

### The airframe and the centre of mass

The Pi sends the airframe the learning flies (`--airframe`, with `--pi`) and its models once a second
(`lab_tap.h` `LAB_MODEL`). The airframe file holds no positions: each motor's column says what it does per full thrust
(acceleration and angular acceleration). With the mass and inertia that gives its force F and torque τ, and its
position across the thrust is F × τ / |F|²; the torque along the thrust is its drag, whose sign gives the spin.

The picture is the drone from above, front up. Each motor's ring fills with its command, the arc beside it shows which
way its propeller turns, and clicking a motor picks it for the motor test. **Learned** draws, dashed, where the learned
model puts each motor; **IMU** where the IMU sits. **CoG** marks the centre of mass three ways:

- **the model's centre**: where the airframe's positions are measured from;
- **learned**: where the learned model says it is. A learned model's motors sit where they really are from the real
  centre of mass, so they are all shifted by the same amount from the description's; the thrust-weighted mean of that
  shift is the offset. It shows once the learning flies on a model that differs from the description (after a
  calibration);
- **from the hover**: in a steady, level hover the motors' torques cancel about the centre of mass, so it sits at the
  thrust-weighted centre of the motors. The page averages each motor's thrust fraction over 2 s while it hovers still
  and level, and weights the flown model's positions and full thrusts with them. A motor weaker than its model shifts
  this too, so it agrees with the learned one only once the motors' thrusts are learned.

Below the picture: the mass, inertia, span, which model flies, the throttle a hover needs (mass × g over the summed full
thrust) and the one it hovered at. **Motors: described and learned** has each motor's position, full thrust (a bar:
described grey, flown in colour), spin and measured lag.

### Attitude and height

An attitude indicator (roll and pitch; the yaw under it is the gyro's, as there's no compass) and a height scale with a
marker for each source: the barometer (from its zero), the rangefinder, the navigation's estimate, and the target while
it flies to one. The charts have the same over time.

## The charts

Hovering a chart puts a crosshair on every chart at that moment, and each legend shows the values there. Click a legend
entry to hide that trace; the choice is kept. **Pause** (or Space) freezes them. The time axis is the Pi's clock when
each frame arrived. Each chart's **Auto** button (top right) fits its scale to what it shows; pressed off, it reads
**Fixed** and holds the range it had, rounded out to its grid lines, with the bottom and top beside it to type over.
A fixed scale cuts off what is beyond it, and the chart's head says so (▲ above, ▼ below). The choice is kept per chart.

On the real drone the fast telemetry arrives at about 80–100 Hz, not 200: the ESP32's link task sends the newest
sample each time it runs (flight.c), so samples in between are skipped, already in the ESP32's own timestamps. While the
Pi's navigation flies it, the ESP32 sends its slow `TELEM` (loop time, program slot) only twice a second.

| Group | Chart | From | Notes |
|---|---|---|---|
| Attitude & IMU | Attitude [°] | LTEL quaternion | Roll and pitch; yaw is off by default (it wraps at ±180°) |
| | Body rates [°/s] | LTEL gyro, averaged over each 5 ms frame | |
| | Commanded angular acceleration [rad/s²] | TUNE_LTEL | What the attitude controller asked for. Needs the link at 460800 baud or faster |
| | Pilot command | The commands dfb_pi sends | Sticks in angle mode |
| | Accelerometer [m/s²] | LTEL specific force, body axes | |
| Motors & power | Motor commands [0–1] | LTEL `u[]`, the throttle each ESC was sent | The dashed line is the pilot's throttle |
| | Battery, current | LTEL and the power monitor (`pmon=`) | Current shows only with a power monitor |
| Position & height | Position from above | The Pi's navigation | A map: the last 30 s of track, the drone turned by its yaw, the ground's flow under it as an arrow, home and the target |
| | Height [m] | Barometer, rangefinder, navigation | |
| | Navigation's acceleration command | Guided commands | While the navigation flies it |
| | Velocity estimate, optical flow and its quality | The Pi's navigation and flow camera (`dfb_flow`) | Shown when they come |

**Sensors** has a line for each sensor the drone could have: IMU, barometer, compass, rangefinder, flow camera, the
navigation's position, power monitor and GPS, with its latest reading and a dot (green reading, amber there but poor or
partial, red set up but silent, grey not on this drone). On connecting, the page asks the ESP32 which sensors it found
(`esp32 show`). **Scan I²C** lists every address that answers on the ESP32's bus (disarmed only). The compass's own
readings aren't in the ESP32's telemetry (no frame carries them). On this drone the compass is off (`mag=-1`), and
nothing answers at the compass addresses (0x0D, 0x1E) on the ESP32's bus, even with the MPU's bypass on.

The strip over the charts: which program flies (built-in or uploaded, and any traps), the telemetry rate, the loop
time, and which model the learning flies. Without the fast frames (an old firmware, or no LTEL), the 20 Hz `TELEM`
still draws attitude, rates and motors.

**Record** keeps every fast sample, and pressing it again saves them as a CSV with one row per LTEL frame (up to 400,000
rows, about half an hour at 200 Hz).

## The control panel

Every button sends one of `dfb_pi`'s text commands to its command port (the same ones `fly.py` and the radio's text
use), and its answer shows under the panel and in the log. The line at the top says who flies it, as the Pi says: the
sticks (angle mode) or the navigation, and the pilot's arm, take-off and landing.

- **Navigation**: Arm (two clicks: the second within 3 s confirms), Disarm, Take off to a height, Hold, Home, Land; a
  move pad (forward, back, left, right, up, down at the chosen speed while a button is held; `move 0 0 0` on release),
  Go to x y z (metres from home), and the heading. It needs a position reference to hold across the ground.
- **Sticks** (angle mode): **Take the sticks** and the page sends `sticks ARM THROTTLE ROLL PITCH YAW` 10 times a
  second: a throttle slider, a roll and pitch pad and a yaw slider that spring back to the middle, a range (25, 50 or
  100% of full stick), and its own Arm (throttle down first; two clicks). If they stop (this tab hidden, the link
  lost), the ESP32's failsafe disarms it on the ground and lands it in the air; Disarm holds the arm switch off for a
  second first, so the motors stop. `dfb_pi` takes text sticks only while the sticks fly it: with the navigation on and
  a position reference (the flow camera), the navigation has it and they are refused. The tab says so.
- **Motor test** (disarmed): hold a motor's button (or All) and it spins at the throttle set; let go and it stops.
- **Setup**: level here, the safety checks, the learning (calibrate while hovering, stop, fly on learned or on the
  description, keep learning in flight), and questions (status, health, height, learning, power, esp32 show, the
  program slot).

Anything held lets go when the window loses focus or the tab is hidden, and Esc disarms from anywhere on the page.

## Editing and sending formulas

- **Formula:** the flight core's ten formulas (`RN_TASK_FORMULAS.core` in `js/rn-sigs.js`), as in LiftLab's formula
  editor. The editor starts from `js/laws.js`, which is what the ESP32's built-in program runs. Edits are kept in this
  browser (`localStorage`, `fclab.*`), and ● marks the edited ones. Ctrl/⌘+Enter checks.
- **Attitude gains:** `TUNE.att` (kR, kW, kI for roll, pitch and yaw), compiled into the program. An uploaded program
  flies with these. The Pi's saved autotune gains (`--tuning drone.dft`) apply only while the built-in program flies.
- **Check** compiles the whole ESP32 program (the flight core's formulas and the navigation's, since the ESP32 takes
  only a program with every formula its built-in one has), adds self-tests and shows its size against the ESP32's
  40 KB. Errors show with their line.
- **Send to drone** checks first, then sends the image to the Pi in 1 KB pieces. The Pi asks again for any piece that
  is lost and checks the CRC, then sends the image to the ESP32 as one frame (about 0.3 s at 921600 baud). The ESP32
  then runs its own loader: its checks and self-tests, 1 s running beside the flying program on the same inputs (a
  number that isn't finite, a trap or its step limit rejects it), a 0.3 s blend, and the swap. The steps tick off as the
  ESP32 reports them. If the program traps after the swap, the previous one takes over within the same control step.
- **Send defaults** sends the unedited formulas and gains: back to the built-in behaviour without a reboot.
- An upload lasts until the ESP32 restarts. If the drone is armed, the page asks first. While the program's bytes cross
  the UART, the Pi can't send commands, so the ESP32 keeps flying on the last one meanwhile (it allows exactly as long
  as that frame takes, and never leaves a failsafe for it).

The drone log shows what the Pi and the ESP32 say. The box under the log sends any `dfb_pi` command (`status`,
`power`, `esp32 show`, …) and shows its reply.

## Without a drone

`runner/pi/test_lab --serve` runs a simulated drone through the real `dfb_pi`. It is a fake ESP32 behind a
pseudo-terminal, running the real flight core and program host on a rigid-body plant, with the test quad's airframe
(so the learning runs and the airframe shows). It stands on the ground until the page's control panel flies it (the
Sticks tab: its `dfb_pi` runs without the navigation); `--stir` flies a gentle stir by itself instead. Then:

```sh
cd runner/pi && sh build.sh
cc -O2 -I.. -I../fc -o test_lab test_lab.c ../fc/nav_core.c ../fc/map_core.c ../fc/fc_core.c ../rn_host.c ../rn.c ../rn_link.c ../rn_builtin.c -lm -lutil
./test_lab --serve [--stir]                          # its dfb_pi's lab port is 14592, commands 14593
python3 runner/ground/wifi_bridge.py --drone 127.0.0.1 --lab-port 14592 --command-port 14593
```

On macOS `dfb_pi` needs a stub for `latch_hw.c` and `-DSOCK_NONBLOCK=0`, and the pseudo-terminal runs at 115200
(`test_lab` passes `--baud 115200` there). At that speed the ESP32 sends plain LTEL, so the commanded-acceleration
chart stays empty.

## The protocol

`runner/pi/lab_tap.h` documents it: hello and stream, program pieces with an upload ID (not a CRC: every image ends in
its own CRC-32, so all images share the residue `0x2144DF1C`), the missing-pieces answer and batched records, and
`LAB_PI`: the Pi's own rangefinder, flow camera, navigation estimate and who flies it, 50 times a second; `LAB_MODEL`
(with `LAB_NAMES` and `LAB_LEARN`): the airframe, the learning's described and flown models and its words, once a
second. The page's pictures and the geometry's arithmetic are in `js/fc-lab-views.js`. The page
side is `js/fc-lab.js`, and the program is built by `js/fc-lab-build.js` (`tools/fc_lab_image.js` builds the same image
from the command line).

Like the command port, the lab port is unauthenticated: anyone on the drone's network can read its telemetry and send
it programs. Keep the drone on a network you trust, or start `dfb_pi` with `--lab-port 0`.

## Checks

- `runner/pi/test_lab.c` (in `runner/test.sh`): the stream (fast telemetry, TELEM, commands, the Pi's own sensors with
  flow readings sent as `dfb_flow` sends them, the airframe and the learning's model), a damaged image refused on
  the Pi, a held-back piece listed missing, the program through `dfb_pi` to the ESP32's real loader and swapped in
  flight with the drone flying on, commands paused only while the program's bytes are on the line, and STATUS's report.
  Its program comes from `tools/fc_lab_image.js`, the page's own builder.
- `tools/test_wifi_bridge.py`: the `/lab` path beside the pilot's page, both directions, commands as JSON, one lab page
  at a time.
