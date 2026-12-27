# Device types

What a device is and what it does live in its definition: a board, a sensor, a motor, a latch, a battery, a power monitor,
a 5 V converter, a radio. Its behaviour is code in the definition, in rn, the flight programs' language. LiftLab's own are
definitions in `defaults/types/`, written exactly like the ones you make.

LiftLab itself has nothing of a device's behaviour. The simulator tells the device's code what is true where it is, and uses
what comes back; the ESP32's firmware has only the general parts (pulses, bridges, buses, encoders) and runs the drivers that
come with the program.

| Device | Its code | Runs |
|---|---|---|
| [sensor](#sensor-definition) | `model`; its chips' `code` (the driver) and `chip` | at its sample rate |
| [motor](#motors) | `model`; on a bus also `driver` and `chip` | every step of the physics, 2000 a second |
| [latch](#latches) | `model` | every step of the physics |
| [wheel](#wheels) | `model` | every step of the physics, wherever it touches |
| [battery, supply, converter](#power) | `model` | every step of the physics |
| [power monitor](#power-monitors) | `model`; its chips' `code` and `chip` | as often as it reads |
| [radio](#radios) | `model` | whenever LiftLab plans |
| [material](#materials) | `model` | when LiftLab works out what is made of it |
| [board](#board-definition) | its firmware, the same C as on the real one | at its loop rate |

## Where types come from

Types come in three layers. A later layer adds to the earlier ones, but never replaces a built-in id.

| Layer | Where it is kept | Who makes it |
|---|---|---|
| built-in | `defaults/types/{boards,sensors,motors,latches,wheels,power,radios,materials}/<id>.json`, packed into `js/defaults-data.js` | LiftLab |
| library | this browser's storage (`liftlab-type-library`) | you, in **Computers → Library…** |
| design | inside the design, at `computers.types` | a design you opened (a file or a shared link) |

A design carries every type it uses that isn't built in. Opening it somewhere the type isn't installed still works: the
type comes back as a *design* type, and the library dialog offers **Save to library**. If your library already has a
type with the same id, yours is used. Removing a type from the library while the open design uses it keeps a copy
with the design.

A sensor part saves its type's id in `stype` (built-in types have none: their id is their `kind`), a joint in `mtype`, a
latch in `ltype`, a wheel in `wtype`, a battery or a supply in its `type`, a link in `kind`; what is made of something, in `material.type`.

## Library

**Computers → Library…** opens it: jobs ([jobs.md](jobs.md)), computers, sensors, motors, latches, wheels, power, radios, materials and setups,
one kind at a time, and **Find** looks through all of them. To put one in the design: **Architecture → + Add**. A part's own
settings have **Edit its type…**: it opens the type (a built-in one as your copy) and the part then uses it. In the library:

- **Clicking a row** opens its type to edit. Yours open as they are; a built-in one opens as your own copy of it
  ("IMU (mine)"), and the built-in stays as it is.
- **Duplicate** (your own types) makes a copy to change apart; **Remove** takes one out of the library.
- **+ New sensor**, **+ New motor** … start a type of your own. A new sensor has one output (`value`), a model that only
  adds noise and a driver in code to fill in. The others start from one of LiftLab's. Saved, it is marked in the list, ready
  to add.

A sensor's **Detailed settings…** (Computers) has a **Drivers** section: every driver its type has, the one in use,
**Use** to switch, the code of a driver in code, and **+ New driver** or **Edit**. For a built-in type these make a
copy of it, yours ("IMU (mine)"), which the part then uses.

The editor holds what you change often:

- **Sensors:** name, tag, what it measures, mass, size, and its settings. For each setting you choose the label, the
  default, the range, and whether it shows on the card (*In view*).
- **Boards:** name, loop rate, draw, mass, size and colour. A microcontroller also has its output, motor, servo, ADC
  and I²C pins; a Linux computer has its GPIO, camera connector and Bluetooth. Its headers: the pins of each row, in order.
- **Motors, latches, wheels, power, radios, materials:** what they are, their settings, the models they come in, and their code.

The code is checked as you type, and the problem is said with its line. The whole definition is editable below that, as JSON.

## What every definition has

- `id` holds lowercase letters, digits and `-`, starts with a letter, and is at most 32 characters. `label` is its name, `tag`
  a short word for its row, `note` a line about it.
- `params` are its settings, with their values at first. Its code reads them as `params.<name>`; a switch is 0 or 1.
- `fields` are its card's settings. Each field is one of these:
  - a slider: `path` names one of `params`, with `min`, `max`, `step`, unit `u`, decimals `dp`, and display scale `k`
    (`"hard": true`: a number typed is held to `hmin`…`hmax` too, or to `min`…`max`; without it any may be typed);
  - a choice: `choices: [[value, label], …]`;
  - a switch: `check: "label"`.

  A field with `"core": true` stays on the card. The others are under **Detailed settings…**. One with `"extra": "structure"` matters only
  to that kind of [extra physics](simulation-physics.md#extra-physics), and shows while it is on.
- `presets` are the models or sizes it comes in: `{ "label": "Model", "choices": { "rs01": { "label": "RS01, 36 V", "values": { … } } } }`.
  `values` are for its `params`, and may have its `mass`; a motor's or a latch's may have a `body`.
- `states` put a number its model returns as `state` into words: `{ "1": { "word": "too hot", "text": "too hot ({tmaxC} °C): …",
  "tone": "bad" } }`. A name in braces is one of its settings, `{amps}` a source's current.

**Its code** is rn, as a flight program's functions are ([fc-runtime.md](fc-runtime.md)): numbers, fixed arrays, lists, records,
no strings, no recursion. `st` is its memory: a number there gets its first value before it is read
(`if (st.at == null) st.at = 0;`). Numbers are 32-bit, as on the ESP32. Code that fails (a list read past its end, a result that
isn't a number) makes the device do nothing: the Console says so once, with the line, and it starts again with a fresh memory.

## Sensor definition

```json
{
 "id": "bmp388", "label": "BMP388", "tag": "Baro", "short": "Baro", "word": "barometer",
 "kind": "baro",
 "bus": "i2c",
 "board": "core",
 "mass": 0.0005, "body": { "size": [0.015, 0.012, 0.003] }, "place": [0, 0, 0.02],
 "params": { "rate": 75, "latency": 10, "noise": 0.05, "drift": 0.005 },
 "fields": [ { "id": "rateBaro", "label": "Sample rate", "path": ["rate"], "min": 1, "max": 200, "step": 1, "u": "Hz", "dp": 0, "core": true } ],
 "drivers": { "auto": { "label": "Auto-detect", "id": 0, "addresses": [0, 118, 119] } },
 "summary": "{rate!} Hz · ±{noise} m{unknown} · {pos}",
 "calibrations": []
}
```

- `kind` is what it measures: `imu`, `mag`, `baro`, `fix`, `flow`, `tof`, or `dev` (outputs of its own). A type
  without a `model` is simulated by LiftLab's for that quantity, driven by your `params` (Models, below).
- `bus` is `i2c`, `serial`, `camera` or `none`.
- `board` is the job whose board it wires to at first: `core` (the flight controller) or `nav` (the Pi).
- `drivers` are the chips it can be. For the built-in quantities, these are the chips the firmware reads natively.
  Addresses may be ranges written as `"8-119"`. A driver with `id: -1` is simulation only. A device of its own may
  have drivers in code instead (Drivers, below).
- `presets` (optional): named sets of values, as the position fix's GPS / RTK / motion capture.
- `probes`, `outputs`, `model` (optional; a `dev` needs them): its own model, below.
- `pins` (optional): the module's pins, `[{ "name": "INT", "role": "in", "optional": true }, …]`. Names are letters,
  digits and `_`, up to 12. Roles:
  - `power`, `ground`, `sda`, `scl`, `tx`, `rx`, `csi`: these follow the board's rails, I²C pair, serial port or camera
    connector.
  - `in` (a signal to the board), `out` (a signal from the board), `adc` (an analog output): each of these is wired to a
    GPIO of its own on the part's card. The card's picker offers only the pins that can do it: an input, an output, or
    an ADC input.

  A wired pin is claimed on the board, so another part on the same GPIO is an overlap error. It is drawn on the pinout
  and the 3D bench, and is saved as `wiring.parts[id].pins`. A needed pin (not `optional`) left unwired is a warning.
  An optional pin that isn't wired sits under **Detailed settings…**. The firmware doesn't read these pins yet: that
  comes with drivers of your own.

## Board definition

| Field | What it is |
|---|---|
| `id`, `label`, `note` | as for sensors; `note` is one line about it |
| `mcu` | `true` for a microcontroller, `false` for a Linux computer |
| `loopHz` | the flight program's loop rate (microcontrollers) |
| `watts` | its typical draw at 5 V while running; the Power settings take a board's own figure instead |
| `depthTime` | Linux computers: how long one picture's depth takes [s]. A computer makes the map only if that is within the job's `react` (1 s); without it, it is too slow for that |
| `firmware` | microcontrollers: `chip` (`esp32`, `esp32s3` or `esp32c3`, the chips LiftLab has firmware for), `chipName`, `imageId`, `boot`, `outputs`, `encoders` (how many it counts), `can` (it has a CAN controller), `linkUart`, `usb` (`own`: the USB socket is the chip's own, so UART0's pins are free while it is plugged in; without it, a USB-to-UART chip shares them) |
| `pins` | microcontrollers: `out`, `inOnly`, `adc`, `i2c` [SDA, SCL], `motors` and `servos` (in order), `uart0` [TX, RX] |
| `linux` | Linux computers: `gpio`, `i2c`, `uart` {port, tx, rx}, `spi`, `camera: "csi"`, `bluetooth` |
| `headers` | the pins on its edges, for the drawings and the 3D bench: `{ "<id>": { "label", "layout": "sides", "top", "hold", "cols": [[left…], [right…]] } }`, each pin `"D15=15"` (its name, its GPIO) or a rail (`"3V3"`). A board may name another's: `"headers": "pizero"` |
| `body` | `size` [m], `mass` [kg], `color`; `fixedSize`, `zeroCamera` for the Pi Zero's shape; `bareChip` for a board with the chip itself on it, no module |
| `groundOnly` | a computer on the ground only (the Mac) |

The ESP32 and Pi Zero `watts` come from a bench measurement:

- **Hardware:** an ESP32 DevKit (Wi-Fi off) and a Pi Zero 1.3 with a USB Wi-Fi adapter, both running LiftLab.
- **Supply:** a 1S pack through a 5 V boost converter.
- **Draw:** 0.48 A together, about 1.55 W at 5 V. Before the Pi booted it was 0.2 A, with peaks to 0.54 A.

The other boards' figures are typical published ones.

A board of a chip family the firmware doesn't support can't be flown for real. Supporting one means porting the
firmware to it, once per family.

## Models

How a sensor behaves in the simulator is its type's model, LiftLab's own sensors included. The simulator says what is true where the sensor is; the model makes a reading of it, at the sensor's
sample rate, and the reading arrives after its delay:

```js
function model(st, p, params, dt) {
  if (st.h == null) st.h = p.field.humidity;
  st.h += (p.field.humidity - st.h) * Math.min(1, dt / params.tau);
  return { humidity: st.h + params.noise * randn(), temperature: p.air.temp };
}
```

- `st` is its memory between samples. It starts again when the model changes or fails.
- `p` is what it senses where it is, in its own axes:
  - `p.t` (s), and `p.effects`: 1 while **GPS sky view, barometer downwash** is on ([extra physics](simulation-physics.md#extra-physics));
  - one record for each probe in the type's `probes`:
    - `motion`: `gyro` (rad/s), `acc` (m/s², specific force), with the motors' vibration;
    - `vibration`: `gyro` and `acc`, the motors' part of `motion` alone;
    - `magnetic`: the field, Earth's at strength 1 plus the motors';
    - `motorField`: the motors' part of `magnetic` alone;
    - `pressure`: `alt` (m), `pa`, `wash` (m/s of prop wash);
    - `position`: `p`, `v` on the map, `sky` (0–1);
    - `ray`: m along its −z, −1 past 50 m;
    - `flow`: `rate` (rad/s), `quality`, `range`, `zoom` (1/s the picture grows);
    - `air`: `speed` (m/s past it), `temp` (°C), `rho`;
    - `power`: the motors' pack, `volts` and `amps`;
  - `p.field.<name>` for each `field:<name>` in `probes`: a map field (below).
- `params` are the part's settings: its type's `params` that are numbers (a switch is 0 or 1).
- `randn()` draws a standard normal number from the noise seed, so the same seeds give the same readings. (`p.noise` has
  eight, drawn before the model runs.)
- It returns its outputs. `null`, or an output that isn't a finite number, means no reading that time.

A model that reads `p.effects` gets a `wash` of 0 and a clear `sky` while the effects are off. A setting named `dropout`
is a switch for a lost signal: while it is on, the sensor gives nothing.

A model of a built-in quantity returns that quantity's outputs, and its readings go where the built-in's do. **Change the
model** in the Device library starts from LiftLab's:

| measures | returns |
| --- | --- |
| motion (IMU) | `gyro[3]`, `accel[3]` |
| heading (compass) | `mag[3]` |
| air pressure | `alt` |
| distance | `range` (−1: none) |
| optical flow | `flow[2]`, `q`, `range`, and `zoom` if it has it |
| position fix | `p[3]`, `v[3]` |

LiftLab's are in `defaults/types/sensors/<kind>.json`; a type without a `model` uses its quantity's.
tools/test_sensor_laws.js holds them to what the simulator read when they were part of it.

### Its filter

A sensor that feels `motion` may have a `filter`: what its chip does to it before it samples. It runs only with the
[vibration through the structure](simulation-physics.md#vibration-through-the-structure) on, 8000 times a second, and what it returns is
what the model then samples, so what is over half the sample rate folds down as on the real chip. The IMU's:

```js
function filter(st, p, params, dt) { … return { gyro, acc }; }   // its low-pass, two poles at params.lowpass
```

`p` has `motion` and `vibration`, as above. A type without one filters as LiftLab's of its quantity.

### Devices of their own

A type whose `kind` is `dev` measures what its model says. It lists its outputs, each a number or 2 or 3 of them:

```json
"kind": "dev", "probes": ["field:humidity", "air"],
"outputs": { "humidity": { "unit": "%" }, "temperature": { "unit": "°C" } }, "model": "function model(st, p, params, dt) { … }"
```

The shipped humidity sensor is one. Its card shows what it reads now, or why it reads nothing.

On the flight controller, `tick` reads a device as `s.dev.<its name>`: the part's name in camelCase, so "Humidity
sensor 1" is `s.dev.humiditySensor1`. It is null until the device has a reading. The flight controller's devices go in
the part order, then the joints whose motors say something, and give at most 95 numbers in all: one for each device, plus its outputs (31 on firmware from before wiring version 22). A program that doesn't read
`s.dev` compiles as before, and runs on older firmware. A device whose driver is simulation only reads null on the
drone; one with a driver in code reads its chip ("Drivers").

### Drivers

A sensor's driver may be rn code, kept with the chip it is for. Drivers in code read an IMU, a barometer, a compass or
a device of its own:

```json
"drivers": { "aht20": { "label": "AHT20", "addresses": [56], "code": "function driver(st, dt) { … }",
                        "chip": "function chip(st, v, params, x) { … }" } }
```

`driver(st, dt)` returns a reading, or `null` when there is none this time:

| kind | reading | runs |
|---|---|---|
| `imu` | `{ gyro: [3] rad/s, accel: [3] m/s² }` | every sample of the flight controller's loop |
| `baro` | `{ alt }` m | every 1 / `rate` s (5 ms at the most often) |
| `mag` | `{ mag: [3] }` µT | every 1 / `rate` s (10 ms at the most often) |
| `dev` | its outputs | every 1 / `rate` s (5 ms at the most often) |

Readings are in the chip's axes, before calibration, as the firmware's own drivers give them. It reads the chip on the
flight controller's I²C bus:

| | |
|---|---|
| `i2cRead(addr, reg, n)` | `n` bytes (1–32, written in the code) from register `reg`, or with `reg` −1 none first. An empty list: it didn't answer. |
| `i2cWrite(addr, b0, b1, …)` | sends 1–32 bytes. 1: sent, 0: not. |
| `addr`, `params` | the part's I²C address and settings: constants, compiled in. |
| `u16`, `s16`, `u24`, `s24` | bytes to a number, high byte first: `s16(b[0], b[1])` (low byte first: `s16(b[1], b[0])`). |
| `bits(x, from, n)`, `byteAt(x, k)` | n bits of a whole number from bit `from` up; its k-th byte. |

Numbers are float32, so whole numbers are exact below 2²⁴.

**On the drone.** The design's drivers in code are compiled into an image of their own (js/sensor-drivers.js
`rtDriversImage`) that goes to the ESP32 with the flight program, after it in the same upload, so no firmware build
is needed. They run in the sensor task (runner/fc/drv_core.c), in memory of their own, apart from the program's
loop; the firmware's wiring names them driver 4 (`imu=4,0x68`). An IMU's, barometer's or compass's reading goes on
as the firmware's own would: calibration, the gyro's offset, the compass's matrix. A device's goes to `s.dev`, in the
design's order (one without a driver in code reads null). A transfer that can't have the bus at once fails rather
than wait. A driver that traps is said once and starts again. Firmware older than this takes no drivers: the page
says to flash the new one. A driver in code goes on the flight controller's board, at an address no other sensor
uses.

**In the simulator.** Every reading of a part with a driver in code goes through it. `chip(st, v, params, x)` is the
chip as the simulator gives it to the driver:

- `v` is what the part's model reads now, in the driver's units (null before its first reading).
- `x` is `{ write, reg, n, bytes, t }`: a write sends `bytes` (`n` of them); a read from `reg` asks for `n`; `t` is
  the simulated time in seconds.
- `chip` returns the bytes read (`[]`: it doesn't answer; fewer than asked: the rest read 0xFF). A write's are
  ignored.

So what the flight program reads went through the driver's decoding, at its rate and the chip's steps and timing.
A part off the drone, or without power, answers nothing. tools/test_code_drivers.js runs every shipped driver
against its chip, and tools/test_drv_core.c replays what they did on the bus through the firmware's driver core.

**Shipped.** MPU6050 / 6500 / 9250, BMP280 / BME280, BMP180, HMC5883L and QMC7983 (each "· code", beside the
firmware's own C drivers, which stay), and the humidity sensor's AHT20. **+ Driver in code** in the Device library
starts one for a device, with a chip from its outputs.

### Map fields

**Environment → Fields** (in the Simulator or the Map editor) lists named quantities over the map: humidity, a gas, a radio signal. Each is a number or
a formula of `x`, `y`, `z` (m) and `t` (s), such as `50 + 10 * Math.sin(t / 60)`. A sensor reads one where it is by
listing `field:<name>` in its probes. A field the map doesn't have reads 0, and the sensor's card says so. Fields
are the map's: they are kept with it, in map files and in recordings. A new map has `humidity` at 50 %.

## Motors

A motor turns a propeller (`"drives": "prop"`) or a joint of a robot (`"joint"`: an arm's, a leg's, a wheel's).

```json
{
 "id": "gearmotor", "label": "Gear motor", "tag": "Gear", "word": "motor", "short": "H-bridge",
 "drives": "joint", "signal": "bridge",
 "command": { "unit": "duty", "lo": "-maxDuty", "hi": "maxDuty", "zero": 0, "turns": "free" },
 "stops": ["zero", "off"], "encoder": "counts", "amps": "stallAmps",
 "mass": 0.031, "body": { "size": [0.07, 0.022, 0.018], "shaft": 0.024 },
 "params": { "volts": 6, "rate": 1500, "torque": 0.078, "stallAmps": 1.5, … },
 "drivers": { "drv8833": { "label": "DRV8833", "inputs": "in-in", "values": { "driverR": 0.36 }, "amps": 1.5, "supply": [2.7, 10.8] }, … },
 "model": "function model(st, p, params, dt) { … }"
}
```

| Field | What it is |
|---|---|
| `signal` | what its wire carries: `pulse` (µs), `pwm` (a duty, one way), `bridge` (a duty, both ways), or a bus: `serial`, `can` |
| `command` | what it is told: `unit` (`µs`, `duty`, `rad`, `rad/s`, `N·m`), its limits `lo` and `hi` and its `zero` (numbers, or a setting's name), `turns` (`range`: between two ends, or `free`). A list of them: its setting `by` says which |
| `stops` | what it can do when its program or its board stops: `zero` (its middle, or standing still), `hold` (the last angle), `off` (lets go). The first unless its card says another |
| `encoder` | the setting with its encoder's counts a turn (0: none fitted); not for a motor on a bus, which says its angle itself |
| `amps` | the setting with the most current it takes, checked against its driver chip |
| `drivers` | the chips a `bridge` motor may be on, below |
| `sensors` | what may be built into a propeller's motor: `{ "tsens": { "label", "rate", "gives": ["temp"], "model" } }`. Its part has one by a setting of that name |
| `body` | a joint's: `size` [m] along what it carries, across, along its shaft; `shaft`, how far that is from its middle; `round` |

**Its model** runs every step of the physics:

```js
function model(st, p, params, dt) { … return { torque, watts, amps, heat, damp, friction, drive, state }; }
```

- `p.cmd` is what its wire carries now, `p.on` 0 while it is let go. A motor on a bus has `p.goal` instead: what its driver told it.
- `p.angle`, `p.speed`: its shaft's [rad, rad/s]. `p.volts` at its supply (0: none), `p.temp` of its windings [°C], `p.t`.
- `torque` on its shaft [N·m] and `watts` from its supply are what it must return. The rest may be left out: `amps` in its
  windings and the `heat` lost there [W]; `damp`, how much its torque falls as it turns faster [N·m·s/rad]; `friction`, what
  holds it either way [N·m]; `drive`, how hard it is driven, −1…1; `pitch`, of a propeller whose blades turn; `state`.

LiftLab does what is the same for every motor: it turns the shaft against its load, stops it at its ends, warms it up and cools
it, drains the pack, shakes the frame, delays the command (`lag`), sits it a little off (`offset`) and breaks it when told to.

A setting left open (`null`) is worked out: a propeller motor's from its thrust and its prop, `inertia`, `heatCapacity` and
`cooling` of a joint's from its torque and its weight.

### Its shaking

How a propeller's motor shakes the frame, with the [vibration through the structure](simulation-physics.md#vibration-through-the-structure) on,
is its type's `vibration`. (Without it: `shake`, `shakeTurn` and `shakeHz`, by a sensor's distance alone.)

```js
function vibration(p, params) {
  const heavy = params.imbalance * 1e-6 * p.own * (p.broken > 0 ? params.broken : 1);
  return { lines: [{ turns: 1, across: heavy * p.speed * p.speed, along: 0, twist: 0, at: params.propHeight * 1e-3 }, …], noise: { across, along, twist, at } };
}
```

- `p`: `speed` [rad/s], `thrust` [N], `torque` [N·m], `radius` [m], `broken` (1: its prop is), and `own`, how far out of balance this
  one is beside an average one.
- `lines` (up to 8) beat `turns` times a turn: `across` the shaft and turning with it, `along` it [N], or as a `twist` about it [N·m], `at` so far out on
  the shaft [m]. `noise` is as strong at every frequency, for each √Hz.

A type without one shakes as LiftLab's brushless motor does. The settings its code reads have `"extra": "structure"`.

### Driver chips

A `bridge` motor's `drivers` are the chips it may be on; its wiring says which. A chip has:

- `inputs`: `in-in` (IN1, IN2, both PWM: DRV8833, L9110S), `pwm-in-in` (PWM, IN1, IN2: TB6612, L298N), `pwm-dir` (PWM and a
  direction), `pwm` (a MOSFET: one way);
- `values`: the settings it changes (its resistance, its voltage drop); `only`: those it leaves no choice of;
- `letsGo: false`: with all its inputs low it brakes, so it can't let the motor go;
- `amps`, `supply` [least, most volts]: what it takes. LiftLab says when the motor or its pack is past them;
- `pwmHz`: the fastest it switches. The board's PWM keeps to it.

### Motors on a bus

A motor with a controller of its own has two more pieces of code. `feedback` names what it says of itself, `goal` the numbers its
controller keeps for the model, `baud` how fast its bus runs at first; `params.busId` is its number there.

`driver(st, u, params, dt)` runs on the board, `params.busHz` times a second. `u` is what the program asks for now, in its
command's unit (`null`: let go). It returns the `feedback` [at most 11 numbers], or `null` when the motor didn't answer. It has:

| | |
|---|---|
| `serialWrite(bytes)`, `serialRead(n, ms)` | up to 64 bytes out, up to `n` back within `ms` |
| `canWrite(id, bytes)`, `canWriteExt(top, id, bytes)` | a frame with an 11-bit id, or a 29-bit one: its upper 13 bits `top`, its lower 16 `id` |
| `canRead(ms)` | the next frame, `{ id, top, n, data }`, or `null` (`top` −1: an 11-bit id) |
| `crc16(bytes, poly, start, reflected)` | a checksum |

`chip(st, v, params, x)` is its controller in the simulator, as the bus sees it. `v` is what was sent, `x` how its shaft really
is (`angle`, `speed`, `torque`, `volts`, `temp`, `t`). It returns its `reply`, and its `goal` when that changed. So a flight
program in the simulator goes through the same driver, the same packets and the same waits as on the robot. Two motors with one
id spoil each other's answers there too.

A motor whose answers hold an angle only within a span (Damiao ±12.5 rad, RobStride ±12.57 rad) has a driver that counts on past
it, so a wheel's `angle` goes on and on. What a real one says beyond its span its makers don't write: to be seen on the first one.

### What the program knows of them

A joint whose motor says something is in `s.dev` by its name, after the sensors: an encoder's `angle` [rad, since the start] and
`speed`, a bus motor's `feedback`. So `s.dev.leftWheel.speed`. Without an answer it is null.

### On the ESP32

The firmware has pulses, MOSFET and bridge outputs, encoder counting, and the two buses. Which motor is which comes with the
wiring ([hardware-wiring.md](hardware-wiring.md)), and a bus motor's driver with the flight program, in the same upload.
They run in a task of their own (runner/fc/mot_core.c), so a slow motor doesn't hold up the program.

When the program stops, each motor does what its `stops` says. If the board itself dies, its pulses and bridges go quiet, but **a
motor with a controller of its own goes on with what it was told last**, unless it has a timeout of its own and that is set.

**Shipped:** ESC and brushless motor, brushed motor on a MOSFET; servo, continuous servo, gear motor (eight driver chips by
name, or another), Feetech STS3215, Dynamixel X, Damiao, RobStride. tools/test_motor_laws.js, test_motor_drivers.js and
test_robot_motors.cjs run them in the simulator, tools/test_mot_core.c their drivers in the firmware's own code. None has been
tried on a real joint motor yet.

## Power

`kind` says which: a `battery` on the airframe, a `supply` off the drone (a USB port, a bench supply), a `converter` that makes a
board's or the servos' 5 V, a `monitor` that reads a source.

```js
function model(st, p, params, dt) { … return { volts, drain, heat, wear, state }; }
```

- `p.amps` is what is drawn from it, `p.t` the time. A battery also gets its `charge` (0…1), `temp` [°C], `cells` that still
  work, and `fade`, the share of its capacity it has lost for good.
- It returns its `volts`; a battery also `drain`, how fast its charge falls [1/s], and may return `heat` [W] and `wear` [1/s].
- A `state` with `"off": true` shuts it off: what it feeds goes dark. A battery may have `sensors` built in, as a motor.

A battery needs `params.cells`, `capacity` [Ah], `startSoc`, `maxA` (`null`: its cells' `rating`) and `tmaxC`, and a `cell`:
`{ "full", "rated", "ref", "low", "flat" }` [V], `mass` [kg for each Ah] and `leads` [kg]. A supply needs `volts` and `maxA`.

**Converters** take `least` to `most` volts and give `volts`. Theirs is asked for `p.amps` at the `p.volts` of its source, and
returns the `amps` it draws from that source. In its `states`, `{amps}` is what it gives. Pick one where a board or the servos get
their 5 V. A board on another board's 5 V pin draws through that board's converter.

### Power monitors

What the drone reads a source's volts and amps with. `bus` is `i2c` (a chip), `adc` (an analog pin) or `none`; `measures` is
`volts`, `amps` or both; `channels` how many sources it reads; `shuntV` the most it reads across its shunt, `maxV` the most it takes.
Its model runs `params.rate` times a second for each channel: `p.volts` and `p.amps` are the source's, and it returns what it
measures of them. An `i2c` one has `drivers`, as a sensor has: the firmware's own (`ina`), or one in code, which reads the chip
through `i2cRead` and `i2cWrite` and comes with the program.

**Shipped:** LiPo, USB port, bench supply; 5 V boost converter, 5 V regulator (BEC); INA3221, INA219, INA226, a voltage divider,
and a plain gauge for a design that doesn't say how it measures its pack.

## Latches

What holds a load and lets it go: a hook, a gripper, a magnet.

```js
function model(st, p, params, dt) { … return { pos, holds, grabs, watts }; }
```

- `p.start` is how it is at take-off (0 open, 1 closed), `p.cmd` what it is told now, `p.on` 1 while its board drives it,
  `p.volts` the servos' rail, `p.load` what hangs from it pulls with [N].
- `pos`: 0 open … 1 closed, as it is drawn. `holds`: 1 while what hangs from it stays; when it goes to 0, that falls.
- `grabs`: 1 when it takes what is within its `params.reach` [m]. `watts`: what it draws.

`body` is its shape: `shape` (`hook`: a jaw that swings; `disc`: a face that lights), `size`, and `hangs`, how far under its middle a
load hangs. **Shipped:** servo hook, electromagnet (three real ones). On the real drone nothing drives a latch yet.

## Wheels

A wheel is a part. On a joint that turns without end (a gear motor's, a continuous servo's, a bus motor's told its speed) it
turns with it and drives the robot; anywhere else it turns freely on its own axle. Put on a bus motor that is told an angle, a
wheel has it told a speed instead (not on one that stands upright: that steers). **+ Add → Wheels** has a driven one with its
motor, a free one and a caster. LiftLab finds where it touches, holds it there until it slips and lets it roll
([the physics](simulation-physics.md#ground-contact-grip-and-wheels)); how its tyre gives and grips is its type's code:

```js
function model(st, p, params, dt) {
  const grip = params.grip * p.grip, side = params.side * p.grip;
  return { load: params.stiffness * p.depth, damp: params.damping, along: grip, across: side, roll: params.rolling, twist: side * params.width / 4 };
}
```

It runs for each place the wheel touches; `st` is that place's memory, new when it touches again. `p` has `t`, `depth` (how far
it is pressed in [m]), `along` and `across` (how fast it slides there, the way it rolls and along its axle [m/s]), `turn` (how fast
it turns [rad/s]) and `grip` (the surface's share of a dry floor's). It returns:

| Name | What it is |
|---|---|
| `load` | what it pushes back with [N] |
| `along`, `across` | the most it holds before it slips, those two ways, as shares of its load |
| `damp` | what each m/s of bouncing takes [N·s/m] |
| `roll` | what it takes to keep it rolling, as a share of its load |
| `twist` | how hard it is to turn on the spot, as an arm [m]: times its load |
| `creep` | how much less far than it rolls it goes, as a share, when it pushes with as much as its load (less push, less of it) |
| `rollers` | what its rollers take to turn, as a share of its load: it gives way across them at that and holds along them |
| `angle` | the two ways turned to the left [rad], as a mecanum wheel's rollers are |
| `fork` | the friction a caster's fork turns against [N·m] |

The first two rows are a must. `params` has `radius` and `width` [m] (a ball only `radius`), a caster's `trail` (its axle behind its fork's),
and what its code needs; `inertia` left out is estimated from its mass. `body` is `{ "shape": "tyre" | "caster" | "ball", "rollers":
how many it has round it }`.

LiftLab comes with a tyre (`tyre`, in four sizes), a swivel caster (`caster`), a ball caster (`ball`), an omni wheel (`omni`) and a
mecanum wheel (`mecanum`). Their sizes and weights are from makers' pages; their stiffness and grip are estimates.

## Materials

What the frame, its arms, a rod, a solid part or a sensor's pads are made of. Its figures are `params`, and `sources` says where each is from; its
code says what they come to:

```js
function model(p, params) {
  return { density: params.density * p.fill, stiffness: params.stiffness * 1e9 * p.fill, shear: params.shear * 1e9 * p.fill, loss: params.loss };
}
```

- `p.hz` is how fast it is shaken, `p.temp` the air [°C], `p.fill` how much of the part's shape is material (0…1: a print's infill, a hollow box).
- It returns its `density` [kg/m³], its `stiffness` bent or pulled (Young's modulus) and in `shear` [Pa], and its `loss` factor: twice the damping
  ratio of a part that rings by itself.
- `params.grip`: how it holds on a dry, hard floor. `sources`: `{ "density": "whose data sheet" }`. `color`: as it is drawn.

On the part's card: **Material**, **Filled**, and **Mass from its material**. A mass you set stays; that switch lets it follow from the size, and starts as full as the
mass makes it. A design keeps `"material": { "type": "petg", "fill": 0.4, "auto": true }`, with the figures of its own you changed. The arms have a
material and a section of their own (`frame.arms`: `shape` `tube` or `bar`, `d` and `wall` or `w` and `h` [m], `from`), a rod its `section`.

**Shipped**, each figure with its source in its file:

| | Density [kg/m³] | Stiffness [GPa] | Loss factor |
|---|---|---|---|
| Carbon plate, tube | 1600, 1500 | 70, 64 | 0.009 |
| PLA, PETG print | 1240, 1270 | 3.1, 1.65 | 0.014, 0.0075 |
| ABS, moulded | 1040 | 2.3 | 0.032 |
| Aluminium | 2700 | 69 | 0.0001 |
| Wood (spruce) | 450 | 10.8 | 0.008 |
| Foam (EPP) | 60 | 0.019 | 0.08 |
| TPU print | 1220 | 0.067 | 0.15 |
| Silicone rubber, 40 Shore A | 1100 | 0.0017 | 0.15 |
| Damping gel, at 50 Hz | 1360 | 0.0012 | 0.65 |

Shear stiffness and grip are mostly estimates, and their `sources` say so. A real part differs: a print by its settings and layers, wood by its
piece. Where it matters, bend or tap yours and put in what you find.

## Radios

A link between the ground and the drone's Pi ([drone-link.md](drone-link.md)).

```js
function model(p, params) { … return { room, late }; }
```

- `room`: the bytes a second it has for data. `late`: how late a message of `p.bytes` comes, one way [s].
- `carrier`: how the link program talks to it: `wifi`, `elrs`, `espnow`, `ble`, `serial`, `nrf24` or `mqtt`. That is C in
  runner/link, so a radio of another kind needs its carrier there first. Its settings the link program is told keep their names.
- `ends`: what is at the drone's end and at the ground's (not for Wi-Fi and MQTT). `wire`: how it is wired.

The link program at both ends keeps to the `room` the code says. One link of a carrier is on at a time.

## Calibration

A part offers the calibrations its type lists in `calibrations`. Each one shows as a card in **Tuning → Calibration**.

**A built-in procedure's id.** The built-in procedures are `imu`, `motors`, `flow` and `compass`. Each one measures the
whole drone, so it shows once, however many parts offer it. They are code in LiftLab, registered with `calRegister`.

**A calibration of its own.** It shows as one card per part:

```json
{ "id": "zero", "label": "Zero offset", "controls": [
  { "type": "steps", "items": ["Set it on the table", "Keep it still"] },
  { "type": "reading", "label": "Altitude", "unit": "m", "output": "value" },
  { "type": "measure", "label": "Measure", "seconds": 3, "stat": "mean", "into": "offset", "param": "drift" },
  { "type": "value", "into": "offset", "label": "Offset", "unit": "m" },
  { "type": "custom", "height": 120, "html": "<div id=o></div>", "js": "liftlab.on('reading', r => o.textContent = r.value)" },
  { "type": "clear" }
] }
```

These are the standard controls:

| Control | What it does |
|---|---|
| `text` | Shows a line of text. |
| `steps` | Shows a numbered list. |
| `reading` | Shows the part's reading, live. |
| `measure` | A button. It collects readings for `seconds` and keeps their `mean`, `std`, `min`, `max` or `range` (times `scale`) as `into`. |
| `value` | A number you can type, kept as `into`. |
| `clear` | Forgets what the calibration found. |
| `custom` | The type's own page; see below. |

`measure` and `value` can also set one of the part's own `params` (`param`), so the simulated part reads as the measured
one.

**Readings** are named numbers:

- a single number is `value`;
- a vector is `x`, `y`, `z`;
- an object gives one name per key, and its vectors give `key.x`, `key.y`, `key.z`.

They come from the simulated part. Readings from the real part come with drivers of your own.

**Where results go.** What a calibration finds is kept in the design at `computers.wiring.parts[<part id>].cals[<id>]`
as `{ at, values }`.

### Custom pages

A `custom` control runs the type's HTML and JavaScript in a sandboxed frame:

- **Sandbox:** it has scripts but not the page's origin, so it can't read LiftLab, the design or the browser's storage.
- **Content policy:** it can't load anything, so it has no network.
- **Messages:** it talks to LiftLab only through the global `liftlab` object:

| `liftlab.` | |
|---|---|
| `part` | `{ name, type, params }`, after `init` |
| `values`, `at` | what the calibration keeps, and when it was measured |
| `on('init' \| 'values' \| 'reading', fn)` | `reading` brings the named numbers, about 10 a second, once subscribed |
| `subscribe(on)` | start or stop the readings |
| `save(values)` | add numbers to what the calibration keeps |
| `setParam(name, value)` | set one of the part's own `params` |

The frame gets LiftLab's colours and fonts as CSS variables (`--ink`, `--panel`, `--accent`, …). It grows to fit its
content, up to 900 px.
