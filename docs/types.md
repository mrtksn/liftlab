# Board and sensor types

What a computer or a sensor *is* lives in data, not in code. LiftLab's own boards and sensors are definitions in
`defaults/types/`, written exactly like the ones you make. The code (js/types.js) reads them and builds the tables the
rest of LiftLab uses.

## Where types come from

Types come in three layers. A later layer adds to the earlier ones, but never replaces a built-in id.

| Layer | Where it is kept | Who makes it |
|---|---|---|
| built-in | `defaults/types/{boards,sensors}/<id>.json`, packed into `js/defaults-data.js` | LiftLab |
| library | this browser's storage (`liftlab-type-library`) | you, in **Computers → Library…** |
| design | inside the design, at `computers.types` | a design you opened (a file or a shared link) |

A design carries every type it uses that isn't built in. Opening it somewhere the type isn't installed still works: the
type comes back as a *design* type, and the library dialog offers **Save to library**. If your library already has a
type with the same id, yours is used. Removing a type from the library while the open design uses it keeps a copy
with the design.

A sensor part saves its type's id in `stype`. Built-in types have no `stype`: their id is their `kind`.

## Device library

**Computers → Library…** opens it: jobs ([jobs.md](jobs.md)), computers, sensors and setups, one kind at a time, and
**Find** looks through all of them. To put one in the design: **Architecture → + Add**. The actions are:

- **Clicking a row** opens its type to edit. Yours open as they are; a built-in one opens as your own copy of it
  ("IMU (mine)"), and the built-in stays as it is.
- **Duplicate** (your own types) makes a copy to change apart; **Remove** takes one out of the library.
- **+ New sensor**, **+ New computer** start a type from a blank start. A new sensor has one output (`value`), a model that only
  adds noise and a driver in code to fill in. A new board starts as an ESP32 to change. Saved, it is marked in the
  list, ready to add.

A sensor's **Detailed settings…** (Computers) has a **Drivers** section: every driver its type has, the one in use,
**Use** to switch, the code of a driver in code, and **+ New driver** or **Edit**. For a built-in type these make a
copy of it, yours ("IMU (mine)"), which the part then uses.

The editor holds what you change often:

- **Sensors:** name, tag, what it measures, mass, size, and its settings. For each setting you choose the label, the
  default, the range, and whether it shows on the card (*In view*).
- **Boards:** name, loop rate, draw, mass, size and colour. A microcontroller also has its output, motor, servo, ADC
  and I²C pins; a Linux computer has its GPIO, camera connector and Bluetooth.

The whole definition is editable below that, as JSON.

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

- `id` holds lowercase letters, digits and `-`, starts with a letter, and is at most 32 characters.
- `kind` is what it measures: `imu`, `mag`, `baro`, `fix`, `flow`, `tof`, or `dev` (outputs of its own). A type
  without a `model` is simulated by LiftLab's for that quantity, driven by your `params` (Models, below).
- `bus` is `i2c`, `serial`, `camera` or `none`.
- `board` is the job whose board it wires to at first: `core` (the flight controller) or `nav` (the Pi).
- `fields` are its card's settings. Each field is one of these:
  - a slider: `path` names one of `params`, with `min`, `max`, `step`, unit `u`, decimals `dp`, and display scale `k`;
  - a choice: `choices: [[value, label], …]`;
  - a switch: `check: "label"`.

  A field with `"core": true` stays on the card. The others are under **Detailed settings…**.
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
| `firmware` | microcontrollers: `chip` (`esp32`, `esp32s3` or `esp32c3`, the chips LiftLab has firmware for), `chipName`, `imageId`, `boot`, `outputs`, `linkUart`, `usb` (`own`: the USB socket is the chip's own, so UART0's pins are free while it is plugged in; without it, a USB-to-UART chip shares them) |
| `pins` | microcontrollers: `out`, `inOnly`, `adc`, `i2c` [SDA, SCL], `motors` and `servos` (in order), `uart0` [TX, RX] |
| `linux` | Linux computers: `gpio`, `i2c`, `uart` {port, tx, rx}, `spi`, `camera: "csi"`, `bluetooth` |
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

How a sensor behaves in the simulator is its type's model: code in rn (the flight programs' language), LiftLab's own
sensors included. The simulator says what is true where the sensor is; the model makes a reading of it, at the sensor's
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
  - `p.t` (s), and `p.effects`: 1 while the world's **Sensor effects** are on;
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

### Devices of their own

A type whose `kind` is `dev` measures what its model says. It lists its outputs, each a number or 2 or 3 of them:

```json
"kind": "dev", "probes": ["field:humidity", "air"],
"outputs": { "humidity": { "unit": "%" }, "temperature": { "unit": "°C" } }, "model": "function model(st, p, params, dt) { … }"
```

The shipped humidity sensor is one. Its card shows what it reads now, or why it reads nothing.

On the flight controller, `tick` reads a device as `s.dev.<its name>`: the part's name in camelCase, so "Humidity
sensor 1" is `s.dev.humiditySensor1`. It is null until the device has a reading. The flight controller's devices go in
the part order and give at most 31 numbers in all: one for each device, plus its outputs. A program that doesn't read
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
