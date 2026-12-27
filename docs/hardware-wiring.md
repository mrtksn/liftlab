# Hardware wiring and custom drivers

Computers shows compact cards for boards, motors/servos, sensors and links. Click a board to edit its name/model and the wiring of its devices, or click a device to assign a board and edit its connection, GPIOs, driver and address. **Wiring overview…** opens all connections in one view, including the ground command module; command-module connections and controls appear first. **Add a board** opens a grouped picker, and **Install…** opens the existing installation guide and downloadable board files. I²C SDA/SCL selectors appear on every I²C sensor card; changing them updates the shared bus for that board. Calibration, board timing and C source are folded into advanced settings. In-use output pins are disabled; conflicting bus/output assignments, duplicate addresses, chip PWM limits and invalid calibrations are reported before settings are sent. GPIO numbers are chip GPIOs (BCM on Pi), not connector positions.

Wiring and custom C source are stored inside `computers.wiring` in the design. Browser storage, named designs, exported/shared design JSON, undo and redo include them. Older designs retain inferred defaults: actuators/IMU/compass/barometer follow the flight core; GPS/flow follow navigation. Explicit board IDs survive board deletion; a connection to a deleted board stays disconnected rather than moving to another board.

## Power and board links

**Power** cards (Computers) show each battery on the airframe: connected to the power distribution (the ESCs or MOSFET stages, and each board through its regulator) or not. A battery is connected unless you disconnect it (`wiring.parts[id].power = false`, saved with the design). With no battery connected, or no battery at all, the drone doesn't turn on: the boards stay dark and the motors stop. The battery's detail also holds the optional voltage-sense input (ADC GPIO and divider on the flight-core board). Add a battery with **Add a part → Battery**.

**Power sources and what they power.** Computers → Power lists every source with what it powers; **Add power** adds one: pick the kind (a battery, a USB port or charger, a bench supply), start from a preset (1S 500 mAh … 6S, USB 2/3 ports, 2 A and 3 A chargers, 5 V and 12 V bench supplies) and name it. Every spec can then be edited: a battery's cells, capacity, the most it gives (C rating × capacity), internal resistance and charge at start; a USB port's or supply's volts and current. A battery is a part on the airframe: its mass follows its cells and capacity (about 21 g per Ah per cell), and Airframe places it. A USB port or bench supply stays off the drone (a warning says so: bench only). A source's detail ticks what it powers: each board, each motor's ESC (one battery per motor works; All ESCs ticks them together), the servos and latches, and each part with a draw of its own (a camera board). Each consumer is on one source (`wiring.power`: `board:ID`, `motor:ID`, `servos`, `part:ID` → the source's id; extra sources in `wiring.sources`). A board fed from another board's 5 V pin draws on that board's source. Designs from before still resolve by the old rules (what each pack feeds, a board's chosen pack) until a box is ticked.

Each board draws its own power at 5 V (Board supplies → draw; defaults by kind: an ESP32 0.4 W and a Pi Zero 1.15 W, from a bench measurement of the two together at 0.48 A from a 1S pack through a boost converter; a Zero 2 W 1.6 W, a Pi 4 3.5 W). Its supply is picked from its source's voltage (Automatic): a boost converter below 5 V, a regulator (BEC) above, straight in from a 5 V source. Converters are types with their behaviour in code, yours too ([types.md, "Power"](types.md#power)); what one draws from its source comes from its code. A board on another board's 5 V pin draws through that board's converter. The Battery settings' avionics draw is now the other electronics on the flight controller (sensors, receiver, LEDs); a design from before had the flight controller's board in it, so it loses that board's draw once, on load. A part that is also a board (a "Pi Zero" mass with its own draw) gets a warning: it would count twice.

The main pack is the first motor's: its specs are copied into the Battery settings (and edits there go back to it), its heat and wear are modelled, and the flight controller's battery input reads it (`battery=`). Every pack keeps its own specs. Problems are listed: a consumer with no source, a converter that can't make 5 V from its source, more draw than a source gives (the boards' draw, and the ESCs' current limits at full throttle), motors on a USB port. In simulation every source drains on its own: a pack sags and runs flat (3.0 V a cell), a USB port shuts off when asked for well over its rating, a bench supply holds its current limit and sags. Each motor runs on its own source's voltage and stops when that source is down; the flight controller's source going down turns the drone off. The battery tile shows the emptiest other pack, and Health lists every source with its charge, voltage and current (and Cut out / Shut off to test it). A second ADC input reads another pack, the boards' (`battery2=PIN,DIVIDER`; the card appears once there is a second pack; a ratio of 2 suits 1S): its voltage is reported as the telemetry item `packs` (id 14), shown in the ground station under Battery. It needs flight firmware with wiring version 15 and the Pi's programs from the same source; a design without it sends no `battery2=` line.

**Power monitor (current and voltage).** An INA219 or INA226 (one channel) or an INA3221 (three) on the flight controller's I²C bus, beside the sensors, measures each pack's voltage and current through a shunt resistor in its + lead, and counts the charge used (mAh). Its card (Hardware → Power & radio, and in each source's Power view) picks the chip, its address (an INA3221's A0 pin: GND 0x40, VS 0x41, SDA 0x42, SCL 0x43), and for each channel the source it watches and its shunt in ohms. Wiring: VS → 3.3 V, GND → GND, SDA and SCL with the sensors; each channel in its source's + lead (the source + → IN+, IN− → what it powers), the source's − on the common ground. A channel reads up to its chip's shunt range over the shunt (an INA3221: 163.8 mV, so 1.6 A with the stock 0.1 Ω, 16 A with 10 mΩ, 32 A with two 10 mΩ in parallel); LiftLab warns when a source can carry more than that (the boards' draw and the ESCs' current limits) or the shunt loses much voltage, and when a source is above the chip's 26 V (36 V for the INA226). The board gets `pmon=CHIP,ADDRESS,USE,SHUNT…` (chip 219, 226 or 3221, or 1: a driver in code, which comes with the flight program; per channel what it watches: 0 nothing, 1 the motors' pack, 2 a second pack, 3 another source; e.g. `pmon=3221,64,2,0.01,1,0.005,0,0.1`), and only once a monitor has been set (older firmware doesn't know the key). The channel on the motors' pack stands in for `battery=` when that has no pin (the sag correction, the arming check, the low-battery warnings), and its current and mAh go into the CRSF battery frame (any radio shows them) in place of the supervisor's estimate; the one on a second pack stands in for `battery2=`. Every channel is reported as the telemetry item `power` (id 15: volts, amps, mAh), shown in the ground station under Battery, and sent to the Pi (link frame 0x8A), where dfb_pi's `power` command and the `liftlab` panel show it and `liftlab power --csv run.csv` logs it with the motors' throttles (a bench run: current against throttle). On the flight controller's console, `power` says it too. It needs flight firmware with wiring version 18 and the Pi's programs from the same source (a monitor's driver in code: version 22).

In the simulator the flight program reads what the monitor's own code makes of the source: its steps, its range, its rate. A design without one, and without a battery pin, has a plain gauge.

**Board links** cards show how each board with a job talks to the flight-core board: a serial link at 921600 baud. For a Pi it lists both ends (ESP UART0 pins fixed by chip; the Pi's `/dev/serial0` on GPIO 14/15, or a USB serial adapter), the wires (TX → RX both ways, shared GND) and what the link carries for that board's tasks; the Pi's serial port is edited there. A link between two microcontrollers is simulated and has no wiring recipe yet. The Wiring overview lists the power first.

The Pi and the ESP32 talk over this serial line only. The drone's links to the ground are another thing: see
[the drone link](drone-link.md).

## Connections and profiles

Select **Use 10DOF module: MPU6050 + BMP180 + HMC5883L** to configure the three existing sensor parts (or add missing parts) on the flight board. They are placed together at the frame origin with one shared I²C bus, at addresses 0x68, 0x77 and 0x1e. Adjust mounting in Airframe to match the physical module. This names the actual chips rather than assuming every module sold as “10DOF” has the same silicon.

The built-in firmware now detects MPU6050-family IMUs, BMP280/BME280, BMP180/BMP085, and HMC5883L or QMC7983 (when selected). MPU bypass exposes the compass on modules with auxiliary I²C wiring. HMC overflow/no-data/read failures are rejected; compass samples expire after 100 ms. Compass bias is in microtesla, with separate XYZ scale correction; the mounting matrix maps sensor axes into body axes. This is manual calibration, not automatic magnetic calibration. The QMC7983 (0x2D or 0x2C, ID 0x32 in register 0x0D) runs at 10 Hz, ±8 G; it wants a read at least every ~150 ms, so one that stops answering after a late read is probed and started again, and one that fell back to standby is restarted. QMC5883L and the MPU9250’s AK8963 are different devices and need other drivers.

Each motor card selects **PWM ESC** or **Brushed motor · MOSFET**. ESCs use the flight board’s **ESC configuration** (the card at the top of Motors & servos, and in the flight board’s dialog). MOSFETs use a gate-control GPIO, shared board frequency (1000–30000 Hz, default 20000 Hz) and individual duty ceiling (1–100%). Modes may be mixed on one flight-core ESP. Servos keep their own 50 Hz timer; motor count and servo count still share the chip’s channel limit.

**ESC configuration.** One per flight board, since its ESC outputs share one timer. **ESC type** fills the fields from a preset: a standard PWM ESC at 400 Hz or at the 50 Hz servo rate (1000–2000 µs), or a toy-drone arm ESC at 490 Hz with a stop pulse. **Custom** is any edited combination. Fields:
- **Signal frequency** (50–490 Hz).
- **Stop pulse** (0: none, or 300 µs to 100 µs under the start pulse). Some ESCs stop on a pulse below their running range: a toy-drone arm ESC on the bench stopped at about 550 µs and started near 1070 µs. With a stop pulse, zero throttle (disarmed, a cutoff, a failure) sends it instead of the start pulse.
- **Start pulse at zero throttle** and **full-throttle pulse**: throttle 0–100% maps linearly between them. The longest pulse must leave 100 µs low in each period.
- **Fewest/most cells**: the pack the ESC takes. A battery outside it is a wiring warning.

The card shows each pulse as a duty cycle as well (what a scope or logic analyser shows). The board gets `esc_hz=` and `esc_us=MIN,MAX[,STOP]`. Two values clear a stop pulse saved earlier, so a standard ESC never keeps one. The stop pulse needs flight firmware newer than build 038dec0 (wiring version 12); older builds refuse three values. Install also sends `vref=`, the pack voltage the exported airframe's thrust tables are for (4 V a cell of the design's battery).

**Our 1S toy-drone ESC:** the [ESC bench notes](../tools/esc-control/README.md) record its measured PWM behavior and the 18 November 2026 supply-voltage test. The user reported normal operation through 5.1 V, arming problems above 5.1 V, and ESC resets above 5.5 V. These are observations from the tested specimen, not a rated voltage range for all matching ESCs.

### Which way is level

The IMU's card has **Level**: which way up the flight controller takes as level. The board gets `level=`:

- **As it sits at power-up** (`level=boot`, the default). The flight controller already keeps still for a second
  at power-up to measure the gyro's offset. It also takes the gravity it reads then as straight up. A sensor fitted
  slightly tilted is trimmed out; start it on a level surface. If it was moving, there is no trim and it says so.
  The same still second sets the accelerometer's gain so that it reads exactly 1 g. A cheap card can read 0.9 g, and
  the attitude estimate trusts its "up" only within 5% of 1 g, so without that gain it would follow the gyro alone
  and drift. `level` measures the gain again. A card started while moving keeps a gain of 1 until then. A
  calibrated card (below) uses its calibration instead.
- **The mount as set in Airframe** (`level=off`): no trim. A sensor fitted tilted shows as a tilt.
- **A fixed trim** (`level=ROLL,PITCH`, degrees: roll −180…180, pitch −90…90, at most 170° from straight up): what a
  level drone reads. Use it to start on a slope, where "as it sits" would be wrong. Measure it once on level ground:
  the `level` command (the drone card's **Level here**, the Pi panel's `L`) reports the trim; enter those numbers here.

A sensor board stood on its edge is fine: the trim is the smallest turn that takes the gravity it reads to straight
up, so a board hinged up by 90° comes out right. What gravity can't tell is a board also turned about straight up
(its X arrow pointing sideways): **Board turned about straight up** (`level_yaw=DEG`, counter-clockwise seen from
above) turns it back. To check, connect LiftLab and tilt the drone by hand: the 3D view should tilt the same way.
Nose down: the drone card's P goes up (positive), R stays near 0; right side down: R goes up. If roll and pitch
swap, set 90 or −90; if both turn the wrong way, 180. Upside down (over 170°) the
trim refuses: give the IMU part its mount in Airframe instead. A new trim restarts the attitude estimate (disarmed),
so it is level again within a second.

`level` (a settings line, the drone card, or `liftlab send flight level`) re-levels it now, disarmed and still, until
a reboot; `level R,P[,Y]` sets a trim and `level yaw Y` the yaw alone, until a reboot; `level none` drops the trim.
The ESP32's `show` lists the trim in use. Needs flight firmware with wiring version 16 for `level_yaw` and trims
over 45° (14 for the rest).

### Sensor calibration

Everything above is measured again at each power-up from however the drone happens to sit, and none of it is kept:
start it on a rope or a slope and it doesn't know which way is up. **Tuning → Calibration**, step 1, measures the IMU
once and keeps it, from a few poses, props off, connected to the drone. The two level ones are on a table, the others
held by hand:

1. **Level, right way up** and **Nose up** (30° or more): the board's whole mount, from which way gravity points in
   each. Level gives the body's up in the board's axes; nose up adds forward. The heading is included, which gravity
   alone can't give.
2. **Nose down**, **Left side down**, **Right side down**, **Upside down**: every axis up and down, so the
   accelerometer's offset and gain on each axis come out of a fit that makes every pose read exactly 1 g. A cheap
   MPU card can be 0.1 g off on one axis: 0.90 g face up, 1.135 g face down.
3. **Level again**: six poses fit six numbers exactly whatever they read, so a seventh shows a pose that moved. It
   must also agree with the first level pose, which the mount rests on.

**Guided calibration** leads through them in the 3D view. The drone is held where it was (only the picture stops;
the simulation or the real drone carries on), the camera comes close and turns to where the move shows best, and the
drone acts out each pose with an arrow for the way it turns. It says what's wrong as you go ("lift the front more: 18°
now", "steady it a little", "the other way round"). A pose must point its way: nose up 30° from level; the sides within
45° of their way, from the mount the first two give; upside down within 30°; level again within 1.8° of the first.

- The first level pose is measured by the drone lying still (`imucal`, below): two readings in a row within 2°. A
  lost question or answer is asked again after 2.5 s.
- The others come from the drone's telemetry, 1.5 s of it, so there's nothing to ask for or lose. A hand's sway
  averages out; only shaking hard (0.25 rad/s) or turning on (3° from one half to the other) isn't taken. The
  telemetry is after the calibration the drone has, so LiftLab asks it for that (`show`) and undoes it, and checks that
  on the level pose. If they don't agree, every pose is asked of the drone, and has to lie still.

Then it goes on to the next. Back, Skip (for the optional ones) and Stop are on its card; at the end, Apply.

`imucal` is the drone's own measurement. The flight controller averages a second of the IMU as the chip reads
it (its axes, before any calibration) and answers `imucal AX AY AZ GX GY GZ`: mm/s² and 0.1 mrad/s, whole numbers,
to fit one radio message. It refuses with `imucal: moving …` if the drone moved more than 0.15 m/s² or 1.7 °/s, which no hand can hold, and `disarm first` while
armed. Without all six side poses, only the mount and one gain for all three axes are measured.

**Apply** keeps it in the design:
- the mount on the IMU part, so the airframe's `imu_R` and the 3D view have the board as it really sits;
- `acc_bias=X,Y,Z` (m/s²), `acc_scale=X,Y,Z` and `gyro_bias=X,Y,Z` (rad/s) on the IMU card, in the board's axes.
  The gyro's offset is still measured at each power-up while the drone stands still. The saved one is for a start while
  it moves, or turns: a slow, steady turn (hanging on a rope) looks like an offset, so a measurement more than 3 °/s from
  the saved one is refused and the saved one used. The console says so; if the drone did stand still, calibrate again.
- the flight program's own level (`levelZ`, `levelX`), if it has one: no Set level and Set nose up needed after it.

**Upload** (Computers, at the top) or Install puts it on the drone. The IMU card shows the calibration and can clear it. Needs flight
firmware with wiring version 20.

### Motors, optical flow and the compass

**Set as leveled**, at the top of **Tuning → Calibration**, is the quick one: stand the drone on something flat, motors
off, and press it. The way it stands is its level at once (the program on the drone, both parts, goes back onto it with
the new `levelZ` and `levelX`, and starts from a fresh memory: a program sent keeps the memory of the one before, its level
too); it says so once the drone itself shows that level. Its front and the accelerometer's calibration stay. The level is the drone's body's, so on
a slope the flight program knows how far it leans and levels itself as it lifts off. **Save** puts it into the design and
keeps it on the drone, through restarts. **Cancel** goes back to the level from before, and so does a restart of the drone
before Save: the ESP32 has the new one in its flash by then, so it is LiftLab that puts the old one back once it is
connected. It needs a program that knows its front already (step 1 done once), and a level less than 45° from the one it
had. (`js/level-set.js`; `tools/test_level_set.cjs`)

**Tuning → Calibration** has four steps, in order. The front is the side lifted in step 1, for all of them.

1. **Which way is up and forward**: the sensor calibration above.
2. **Which motor is where**: props off, spin one output at a time, tap where it turned and which way. Apply gives each
   motor in the design the GPIO that spins it, and its direction (and `yawSign`, in a flight program that has it). On a
   quad it refuses directions that can't hold a heading (motors diagonally across must turn the same way).
3. **How the optical flow sensor sits**: connected, the program stopped, props off. Tilt the drone by hand over a
   patterned floor in good light, half a metre up or more: nose up and down, then side to side. It ends by itself once
   the angle holds still within 1°. It works on the readings, whatever sensor sends them: a camera through `dfb_flow`,
   or another program that sends `dfb_pi` its `flow T DT FX FY Q` lines (rad/s; `runner/pi/flow_in.h`).
4. **The compass**: connected, the program stopped, props off, away from metal. Turn the drone once, slowly, flat on a
   table; the ring fills as it goes round and it ends by itself. The readings go round a circle: its centre is what the
   drone itself adds (the motors' magnets, steel: `mag_bias`), the way it faces against the gyro's turn axis is the
   compass mounted tilted against the design (its mount, so `mag_matrix`), and a squashed circle its gains (`mag_scale`,
   when the compass's axes lie along the drone's). It shows how far the compass's headings were from the gyro's before
   and after, and refuses a turn that isn't a circle, a weak level field, or headings that still disagree. It reads the
   compass with the design's settings, which must be on the drone. How it is turned about the vertical changes nothing:
   the flight program takes its heading from the start. (`js/compass-cal.js`; `tools/test_compass_cal.js`)

**Upload** (Computers, at the top; also under the steps) lists what of the design the drone lacks and sends what you tick: the ESP32's settings (it restarts), the sensors' places `drone.dnc` (`dfb_pi` restarts, its flight logs go), the links, the program. It's greyed out while the drone has all of it.

Each result goes everywhere it's used at once (`js/calibration.js`): the design, so the gauge and the simulated drone
have the board and the flow sensor as they really sit; a flight program's own level (`levelZ`, `levelX`), in the
design, in the FC lab's edits and on the drone; and the bench. The program's own **Set level** and **Set nose up**, on
the drone, set the IMU in the design the same way. If the two still differ by more than 5°, step 3 says so first.

How the flow is fitted: turning alone moves the floor past the sensor by exactly the angle turned, so the Pi fits the
readings against the gyro (`flowcal`, `runner/pi/flow_in.c`). That gives the sensor's turn, whether it reads mirrored,
and how many times the real rate it reads. `drone.dnc` carries all three as one matrix, and `dfb_pi` puts every reading
right with it, so the sensor's own program needs no change. A slide or a swing on a rope also moves the sensor, and
what that does to the reading depends on the height. The little a hand adds leaves the angle right but can put the
scale off by 10–20%, so the scale only changes when it is more than 25% off. Another sensor, or its program set
otherwise, means measuring again. It needs a `dfb_pi` that takes the IMU's mount (`tools/deploy_pi.sh`).

Distances (the motors' spacing, where the sensors sit) and the weight aren't measured: turning the drone by hand
shows them no better than the hand's own sway. They stay in Airframe, from a ruler and a scale.

### When the IMU stops answering

A voltage dip or a spike from the motors starting can knock the IMU out. The flight controller brings it back by
itself, step by step, and says each step (the Pi's log, the drone card): after 10 ms without a reading it resets the
I²C bus (clocking out a chip that holds SDA low) and writes the IMU's settings again, which also wakes an MPU that
reset itself (it wakes up asleep, reading zeros); then a chip reset; then, if none was found, it looks again (an IMU
powered after the ESP32). Retries slow down to one every 2 s; one that answers but reset itself is set up at once. A
silent chip is asked less and less often (the IMU at least every 20 ms, the others every 160 ms), so it slows down
neither the flight loop nor the Pi's link. Readings that can't be real count as missing: all
zeros, all ones, or 25 the same in a row. Each start frees a stuck bus first and looks for the IMU three times.
`show` says how many times it came back since the start: more than none means the wiring or the supply needs work
(short I²C wires away from the motor leads, 10 µF + 100 nF at the module).

A chip latched up by a spike answers nothing, whatever the bus sends: only taking its power away clears it, and a
reset of the ESP32 alone doesn't. The IMU card's **Power switch** (`imu_power=PIN[,LEVEL]`) puts its supply on a
GPIO: the module's VCC straight from the pin (a GY-521 or GY-87 draws a few mA; LEVEL 1, the default), or a P-MOSFET's
gate (LEVEL 0: on while low; a pull-up on the gate keeps it off while the ESP32 resets). The flight controller then
switches it off for 100 ms at every start and as the last recovery step (at most every 2 s), with the bus's lines
held low meanwhile so they don't keep it half powered. The sensors sharing the module's supply restart with it and
are found again. What the drone does meanwhile is its program's to say
([flight-program.md](flight-program.md)); this brings the IMU back without pulling the batteries. Needs flight firmware with wiring version 19.

### Safety off

`safety off` (a settings line, or the Pi panel's `!` twice) lets it arm without the "not level" check, and stops the
crash cut-off: a big tilt no longer stops the motors. It's for bench work with the sensor out of the drone, where its
attitude means nothing. It needs the drone disarmed. `safety on` restores the checks at any time, and so does every
start: it is never saved. The telemetry carries it (the Pi panel shows **SAFETY OFF**), and so does `show`.

MOSFET mode is active-high and runs in one direction. It switches an external power stage; the motor never connects directly to a GPIO. Use a gate driver or a MOSFET suitable for the GPIO’s 3.3 V drive, external gate pulldown, common ground and flyback protection appropriate to the motor circuit. The external pulldown holds the gate off before firmware takes control. Software starts with a low gate and zero duty, stops unused motors, and shuts outputs down on peripheral failures. ESCs get their stop pulse (or, without one, their start pulse) when stopped. The flight core’s controlled-descent failsafe remains active; crash/disarm cutoffs and hardware shutdown yield zero MOSFET duty.

MOSFET output uses 10-bit PWM (0–1023); ESC/servo pulses use 14-bit timers on the APB clock. The frequency is shared across MOSFET motors on the board, while duty ceilings are individual. A duty ceiling clips the requested output; controller allocation, headroom estimates and native learning telemetry currently use the full motor model/requested throttle. Match the Airframe motor model to the actual motor/prop and validate reduced authority separately. DShot isn't supported, and a propeller's motor turns one way.

Servo rows define centre pulse and microseconds per radian; negative scaling reverses direction. Physical motor/prop/servo response is configured in Airframe; simulator models remain separate from sensor register code.

### Joints' motors

A joint is moved by a servo, a gear motor on an H-bridge, or a motor on a bus ([types.md, "Motors"](types.md#motors)). Its card
has its type, its driver chip and its pins. A pin you haven't chosen is picked: a servo gets the board's next servo pin, a bridge
the board's other free pins, an encoder first those that only listen. Yours stay as you set them.

| Motor | Wires | Needs |
|---|---|---|
| servo | signal | its own 5–6 V; common ground |
| gear motor | its chip's inputs: IN1, IN2 · PWM, IN1, IN2 · PWM, DIR | both inputs the same while the ESP32 starts, so it stands still: a pulldown (10 kΩ) on each, or the pull-ups many L9110S modules have. Those go to the motor's supply: keep it at 5 V. A TB6612's STBY high |
| its encoder | A, B | pull-ups if it has open-drain outputs: GPIO 34–39 of an ESP32 have none of their own. Turning the wrong way: swap A and B |
| serial bus (Feetech, Dynamixel) | TX, RX of a UART of its own, up to 12 motors on it | an adapter from TX and RX to the motors' one wire (or RS-485, with a direction pin) |
| CAN bus (Damiao, RobStride) | TX, RX | a CAN transceiver, and 120 Ω at both ends of the line |

A board drives 8 servos, 12 motors on bridges and buses, and 16 outputs in all, propellers included. An ESP32 counts 8 encoders, an
S3 4, a C3 none. Every motor on a bus needs a number of its own, and the bus one speed.

An input that comes loose can start a motor on a bridge: its supply off before you move a wire.

**When it stops** (its card): to its middle or standing still, held, or let go, as its type can. It happens when the program stops,
panics or isn't there. If the board itself loses power, a motor on a bus goes on with what it was told last, unless it has a
timeout of its own.

The board gets, after the clears `drives=`, `enc_counts=`, `servo_stop=`, `servo_bus=-1` and `can=-1`:

| Line | |
|---|---|
| `drive_a=`, `drive_b=`, `drive_c=` | each motor's pins, −1: none |
| `drive_lo=`, `drive_hi=` | what it takes, least and most: a duty, or a bus motor's own unit |
| `drive_stop=`, `servo_stop=` | 0 its zero, 1 held, 2 let go |
| `drive_brake=` | where a bridge brakes: 1 between the pulses, 2 at zero, 3 both |
| `enc_a=`, `enc_b=`, `enc_counts=` | the encoders' pins, and counts a turn of the joint |
| `servo_bus=TX,RX,DIR,BAUD` · `can=TX,RX,KBPS` | the buses |
| `drives=` | what each is: 1 two PWM inputs, 2 PWM and direction, 3 PWM and two inputs, 4 the serial bus, 5 CAN |

`tick` returns them after the propellers' motors and the servos, in this order ([fc-runtime.md](fc-runtime.md)). It needs flight
firmware with wiring version 22.

Battery voltage uses an ADC1 GPIO and a resistor-divider ratio. These settings are now part of the design and sent by Install; sending hardware settings replaces battery/radio assignments previously entered manually. Command-module buttons, stick ADCs, LED/buzzer and transmitter UART pins are also saved in the design and used by its installation guide.

A latch works in the simulator only: nothing drives one on the real drone yet, and its card says so.

Pi board-link, GPS and radio cards use serial device paths. `/dev/serial0` maps to fixed GPIO 14 TX / 15 RX; a USB adapter uses no Pi GPIO. The default flight link reserves GPIO 14/15; moving it to a USB serial path frees them. Duplicate serial ports and GPIO claims are rejected. ESP UART0 pins remain fixed by chip.

Real outputs and onboard IMU, barometer, compass and ToF drivers currently live on the flight-core ESP. Other board assignments can be planned and are flagged as unsupported for deployment. NMEA GPS uses a Pi serial device path. Pi I²C sensors, distributed motor outputs and optical-flow hardware are not implemented. The simulator only feeds the flight core sensors assigned to its board; motor outputs assigned elsewhere/off are held off.

### TOF250 rangefinder

Add **ToF rangefinder** in Airframe. The default is the flight-core ESP32's shared I²C bus at 7-bit address `0x52`. To record a Pi connection, open the rangefinder under **Computers → Sensors** and assign it to the Pi. Computers shows the bus pins and lets you select another address for a reconfigured module. Connect SDA, SCL and GND, and supply the module within its 3.3–5 V rating. Use a bidirectional level shifter if the module side has 5 V I²C pull-ups. Leave the module's UART leads disconnected for I²C. [HCJ TOF250 datasheet](https://mechaimage.godohosting.com/mecha_datasheets/584095/TOF250%20datasheet.pdf)

**Raspberry Pi.** The default header bus uses GPIO 2 (physical pin 3) for SDA and GPIO 3 (physical pin 5) for SCL. `dfb_pi --range tof250:/dev/i2c-1:0x52` reads it at 10 Hz and gives it to the navigation as the downward flow camera's rangefinder: the height above the ground near it, from which the barometer's offset is learned for higher up (see [the Pi suite](pi-suite.md)); `liftlab send flight height` shows the rangefinder, the barometer and the fused height side by side. Send wiring sends the ESP32 `tof=-1` to clear any previous ESP32 rangefinder assignment. Older firmware can ignore this reset when the design has no ESP32 rangefinder.

**ESP32.** Install the updated flight firmware and send the wiring settings. The console setting is `tof=82` at the factory address or `tof=-1` to disable it. Open **Install → Check → Messages and settings** to see the reading over USB. The firmware polls at 10 Hz and reports metres, out of range, or unavailable. The module may cap a return at 2.50 m. Check the reading against a wall at a measured distance. [HCJ I²C example](https://blog.csdn.net/HCJ_Application/article/details/124678978)

In simulation the sensor looks along its local −Z axis by default, with a 0.05–2.50 m range. Adjust the mount to aim it elsewhere. The 3D view shows its beam and **Health → State estimate** shows the reading. The measurement is distance along the beam. The flight controller continues to derive altitude from its existing references.

## On the bench, without a Pi

A Mac or a Linux computer can stand in for the Pi, over the ESP32's USB: a board whose USB goes through a CP2102 or a CH340 (an S3's
own USB takes settings, but no program). With its firmware and wiring installed, and the installer closed:

```
sh runner/pi/build.sh
mkdir -p /tmp/bench && cd /tmp/bench                       # it keeps its files where it runs
PATH_TO_LIFTLAB/runner/pi/dfb_pi --link /dev/cu.usbserial-0001 --link-watch 3
python3 PATH_TO_LIFTLAB/runner/ground/wifi_bridge.py --drone 127.0.0.1      # in a second terminal
```

Then Connect to drone, Upload, Run. Motors have a supply of their own, its ground joined to the ESP32's.

A robot with an ESP32 alone, like the shipped Rover, is driven this way too: on its USB cable, or with a pair of serial radios on pins
of its own (`link_uart=TX,RX`), the other one on the computer. Neither has been tried with a rover yet.

To try it: [Motor bench](https://mrtksn.github.io/liftlab/#design=v1.pVZRb9s2EP4rhwNaNBijUHadNcyyoimKrQ_FBmTFHmI_UBJlsaZIjaTiuIb_-3CUHDst2rVdHhLdkXf33cePx2yxdr6VEQVW3ll1WjtfqtNC2bI5rVTQS4sM75QP2lkUOUMrW4UC37noPKR9yHDcKbZY-7TOs3zGBuOmkZ2iJam8Q4Gd16FFhkF_VChueZafM57ljGd8smAYOmkp_gXDsnG-ou_JjGFsdLkig08Zalui4DuGpWu7gOJ2i7pCkU8Yxg1Vww9O24iP4SLDzoVUk88Yp4rTBcNG26V69RHFBR-NNwYFZ9iOuZZK-nZM0LqKXLKPjixpezluliEM8HKGtdTm3bDzg2xxx0Z80wd8RtvVAd4r334CLuOTPT75MRVQZkDonRkqGmWXsdlT8lCfjJV1a4si-l4x7KRXNhI7uwXDQsao_IYOxLg1imk2ZVgqYwKK5wxL2clSxw2KnBb8W4rkGT9nGKL08caVSQaxlfevUZzzodnfFWloqHfUPOUl_QRlw35ZHxvx2FChfN1HFBM6fHmnndVl-Dv1Wnm5ppwGxWTHUNk77Z1tU19blG2h0ycJpfMqhN4rFDnPp-ShGs6_qWtVxoCiliYo4jE6fyPbzqiAYjaKqY_KB8pZOOmrI2kxXGlboUAVuunkcHRvbv5MZpRhRduxdF7hgqheetdTyHYf2sryEPhbWoUQZaS7dZShlR2pwciSEjG06j5eE5y3FYopS9oZkI1517rWyNA9HHkzSMa45QO5tU59jpLQZez93iZ57pszPoyZRpoo1WyfavSNufZEyqiIep4-tUs66txaeToCTt-eBsxZpe7OYty8v7nO8cDOsZ_jMZbQWbf-HM1k9k2djRFlI60l3eQMjU-0_CCewqjPweTfRvMY8YOVg_Jamu8sXsiedJvPJnQGjTT1_2ne-nry_GsIHktjgLAqaDjn_FMRhE5X6o5nHGn0DCf6nwjaf2L8HMB30V94tyJVotF1NLI4TW9eZlwpjchfvJiejQtI13etvbZLur6d9DENhXxCvyuv74Y0F3nO6b502qKYnKePa-pnt2MYXO9LdRghGIjpsZs-FIdR8P7mGmrvWoiNgv0Ueng1MEwOcfsX99EzHPquMxsatM4Q0Bk9B_evaFYuHq7iONJEvkeSnjRBLVGF3QC5jmvp1dHM8r2NuiXld959UGUauCPNW4zpUca6tyVNMSD7WYgMAoOVdUVgUMUT2M4twNkZ_GEVpLLgLEgovK6WKoO_GgXB6Ep5SNwG0BGKDTTSVpdw7WIDa7kJ4HsbYMoZnHOQtoKcc3gCtfNr6SsGIbouMCLRJiaDbBUUslxlVF7X8CzELMLVFdjemBPYwmDDxcUlfTbKVHAF-SXs9gGph6wgBL8Cz2bw9Olh59UV8JN9Dn5JMYcsn0W-hBzEuC1hyTppdXlyBGLMQNY7GZus1fbZxQUbfD8Rk2lL6WyIEKLqAlzB7UAIIzYYcAan5Dglz2nO-YKB3uerjXN-IOEM8mx2nK7q4wauQMMv8DO8HLLf6gWIsZPQKVWl_V7F3lvYguujgNsUeAZDqdC4tYBtyiaGnDsGqVEBHHaXc7ubW9zRfyVpKmOSxhxTkTkKuCUbBsXQzzxJnVbmmDDMkR3WjCyUGRaHq3D7ZPFoA6l4DE4Ce7TYaktrRNOxV96T97GT-EjeI9-dNH1Cxgffjn0FOynhS9AfFP4F6EUfo7NzHMvQnwUbeCPCj2ibI3E-7FwMXNP_NTZEaWky4DbRv9vt_gU), one gear motor on an L9110S (GPIO 26 to A-IA, 25 to A-IB) with a
slider and a run both ways. Its slider at 0 before Run: it starts where the slider is.

## Sending a design

MOSFET mode requires the updated chip-specific flight firmware (wiring version 6). Old saved designs and old flash wiring default to PWM ESCs. Keep MOSFET motor power disconnected while flashing/configuring; send the saved driver settings and restart before applying motor power. Current firmware drives no motor or servo pin until wiring is saved; a board that still holds wiring saved by older firmware keeps its ESC pulses, which are not a zero-duty MOSFET signal. Install the new chip-specific firmware, then send hardware settings and reboot, then send the airframe. The installer and manual commands use the saved wiring. Firmware checks each setting independently and refuses reserved pins/conflicts; a failed sequence may leave pending settings changed but does not save them or alter running wiring. `show` reports pending/running wiring, sensor profile numbers and detected chips.

The airframe button currently bypasses the hardware-settings validation and does not track whether the intended settings/custom firmware were installed and rebooted. Follow the sequence above and verify `show`; uploading an airframe alone does not configure its GPIOs or motor drivers. The install telemetry can also incorrectly show **NO GYRO** for a working custom IMU driver. These are pending bugs, described in the [review](review-2026-10-06.md).

Profiles: `imu=driver,address`, `baro=driver,address`, `mag=driver,address`. Drivers are -1 off, 0 auto, 1 MPU/BMP280/HMC5883L, 2 LIS3DH/BMP180/QMC7983, 3 custom C, 4 in code (it comes with the flight program: [types.md, "Drivers"](types.md#drivers)). Address 0 uses the driver’s defaults. `motor_driver=` lists 0 ESC / 1 MOSFET in airframe order; `motor_max=` lists duty ceilings in percent; `brushed_hz=` sets the shared duty-PWM frequency. Empty driver/ceiling lists reset to ESC/100% defaults. `i2c=SDA,SCL`; `mag_matrix=` nine row-major rotation values; `mag_bias=` three offsets; `mag_scale=` three scale factors. Existing version-2 through version-5 saved firmware wiring migrates to version 6; existing IMU/barometer auto-detection remains, compass starts disabled.

## Custom C driver editor

Each flight board has a folded **custom sensor drivers (C)** editor under Board settings & custom code, with MPU6050, BMP180, HMC5883L and combined 10DOF presets. Load a preset, edit, and **Save driver code in design**. Choose **Custom C driver** on each corresponding sensor row. Saving source does not execute or compile it.

Export `custom_sensors.h`, copy it to `runner/fc/esp32/main/custom_sensors.h` and rebuild with ESP-IDF 5.3.2:

```sh
cp /path/to/custom_sensors.h runner/fc/esp32/main/custom_sensors.h
sh tools/build_firmware.sh
```

In Install → Firmware → Options, choose **Use firmware files from this computer**, select the bootloader, partition table and application from the correct `firmware/<chip>-flight/` folder, and flash. Then send the saved settings. If the board already has the matching custom build, the explicit checkbox allows configuration without reflashing. Chip-ID checks apply to custom binaries too. Runtime C source upload, browser C compilation and automatic binary/source matching are not implemented.

The interface uses `custom_read(address, register, buffer, length)` and `custom_write(address, register, value)` (0 success, -1 failure). Register transactions are limited to 7-bit addresses 8–119 and reads of 1–64 bytes. Driver init returns 0 success. IMU read returns 0 success and sets `have_gyro`; barometer/compass read returns 1 only for a new sample, 0 otherwise. Units: gyro rad/s, acceleration m/s², relative height m, compass µT in sensor axes. Mounting/bias/scale are applied afterwards; custom IMU gyro bias is measured at startup. Use `esp_timer_get_time()` for conversion deadlines. Do not delay/block inside read callbacks; init runs before flight tasks start.

These are native C drivers with access to the firmware, not sandboxed programs. They must be compiled and tested for timing and sensor units. Unsaved editor drafts survive pin changes within the current design; loading another design clears them. Save driver code to include it in exported designs.

The browser simulation uses its existing sensor models; it does not execute these C register drivers. A single compiled header serves the board; separate custom implementations for multiple sensors of the same kind need firmware extensions.

## AI agent

The AI agent can inspect and edit saved hardware wiring without enabling **Run JavaScript**. `get_computers` returns stable board IDs; `set_computers` preserves those IDs when renaming, reordering or changing a board. Include existing IDs in edits. New boards receive new IDs; removing a board leaves its explicit connections disconnected.

Current API caveat: `get_computers` includes read-only `flight_loop_hz` on the flight-core board, but `set_computers` rejects that field. Until the round-trip bug is fixed, pass only `id`, `name`, `kind` and `tasks` for each board. `get_install_settings.ready` checks wiring, not complete physical task support; it currently misses the unsupported navigation-on-MCU assignment. Check the [board capability table](boards.md) as well.

`get_hardware` lists boards, devices and profiles, or returns one board’s pins, assignments and checks. `get_wiring_overview` reads the connection list. `set_hardware` changes device assignments/GPIOs, sensor profiles/addresses, shared buses, motor drivers/duty limits, servo calibration, battery/radio wiring, Pi serial ports and command-module inputs. Related changes can be batched atomically. New validation errors reject the entire edit; `draft=true` deliberately saves incomplete/unsupported wiring and reports blockers. Existing errors can remain during incremental repairs. `get_install_settings` reads the resulting settings; it does not send them.

`apply_hardware_preset` uses the same 10DOF preset as the UI. `get_driver_code` reads saved source or presets in chunks; `set_driver_code` saves full source or a preset, respects the formula-edit confirmation preference, and refuses to overwrite an unsaved editor draft. Changes use the normal design save/reset/undo paths. Custom C still requires export, an ESP-IDF rebuild, custom firmware installation and **Custom C driver** selection on the sensors. These tools do not compile C or flash/control physical hardware.

Examples: “Check my wiring for GPIO conflicts”, “Use a brushed MOSFET driver for M1 with a 60% ceiling at 12 kHz”, or “Configure my 10DOF module and show its wiring.”

## Validation

`node tools/test_agent_hardware.js` checks registered agent tools: board identity, atomic GPIO/port validation, installation settings, ground wiring persistence, 10DOF sensor creation, C source chunking and editor-draft/confirmation protection. The host CI jobs run these checks.

`tools/test_motor_outputs.c` compiles the production configuration/output modules against mocked GPIO/LEDC calls for ESP32/S3/C3. It checks mixed timers, zero-duty startup/shutdown, duty ceilings, invalid commands, failed setup/writes, channel limits and versioned flash migration. These host tests run in CI alongside chip firmware builds; they do not verify physical waveforms.

`node tools/test_hardware_wiring.js` checks profiles, pin/address conflicts, persistence and board-ID stability. `node tools/test_board_install.js` checks bundles and generated installation-command ordering; it does not prove the airframe upload is gated on wiring validation. Compile/run `tools/test_sensor_drivers.c` to check the Bosch BMP180 published pressure example, nonblocking conversion sequence, MPU units/bypass, HMC axis ordering/overflow, and I²C failures. `python3 tools/sync_driver_presets.py --check` prevents the browser presets drifting from the compiled template.

Firmware compilation and fake-register tests have passed; physical sensors and flight are untested. Datasheet references: [Bosch BMP180](https://cdn-shop.adafruit.com/datasheets/BST-BMP180-DS000-09.pdf), [Honeywell HMC5883L](https://cdn.sparkfun.com/datasheets/Sensors/Magneto/HMC5883L-FDS.pdf).

## Why C compilation is not in the browser yet

C compilation in a browser is possible: [Wasmer demonstrates Clang running in WebAssembly](https://wasmer.io/posts/clang-in-browser). This project currently contains the compiled flight controller and a formula compiler, but no C compiler/runtime toolchain for editor source.

There are two distinct outputs: a WebAssembly driver for browser tests, and native ESP firmware built against ESP-IDF for the selected chip. A browser driver additionally needs simulated I²C registers, conversion timing and device responses; the current sensor models produce measurements rather than emulate registers. WebAssembly output cannot be flashed as the ESP application. ESP32/S3 use Xtensa, while C3 uses RISC-V ([Espressif toolchains](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/tools/idf-tools.html)).

Follow-up architecture: load a C compiler on demand in a worker, compile against a small portable driver interface, run against virtual register buses with time limits and diagnostics, then provide a chip-specific firmware build path. Pure GitHub Pages currently provides neither that compiler nor an ESP-IDF build service. Custom SPI, UART and ADC sensor drivers need additional firmware interfaces; the current C callbacks expose I²C.
