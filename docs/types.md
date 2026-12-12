# Board and sensor types

What a computer or a sensor *is* lives in data, not in code. LiftLab's own boards and sensors are definitions in
`defaults/types/`, written exactly like the ones you make. The code (js/types.js) reads them and builds the tables the
rest of LiftLab uses.

## Where types come from

Types come in three layers. A later layer adds to the earlier ones, but never replaces a built-in id.

| Layer | Where it is kept | Who makes it |
|---|---|---|
| built-in | `defaults/types/{boards,sensors}/<id>.json`, packed into `js/defaults-data.js` | LiftLab |
| library | this browser's storage (`liftlab-type-library`) | you, in **Computers → + Add → Device library…** |
| design | inside the design, at `computers.types` | a design you opened (a file or a shared link) |

A design carries every type it uses that isn't built in. Opening it somewhere the type isn't installed still works: the
type comes back as a *design* type, and the library dialog offers **Save to library**. If your library already has a
type with the same id, yours is used. Removing a type from the library while the open design uses it keeps a copy
with the design.

A sensor part saves its type's id in `stype`. Built-in types have no `stype`: their id is their `kind`.

## Device library

Open it from **Computers → + Add → Device library…**. It lists every sensor and board type with these actions:

- **Add** puts one in the design.
- **Duplicate** starts a type of your own from it.
- **Edit** and **Remove** work on your own types.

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
- `kind` is what it measures: `imu`, `mag`, `baro`, `fix`, `flow` or `tof`. The simulation is that quantity's built-in
  model, driven by your `params`. Models of your own, written in code, come next.
- `bus` is `i2c`, `serial`, `camera` or `none`.
- `board` is the duty whose board it wires to at first: `core` (the flight controller) or `nav` (the Pi).
- `fields` are its card's settings. Each field is one of these:
  - a slider: `path` names one of `params`, with `min`, `max`, `step`, unit `u`, decimals `dp`, and display scale `k`;
  - a choice: `choices: [[value, label], …]`;
  - a switch: `check: "label"`.

  A field with `"core": true` stays on the card. The others are under **Detailed settings…**.
- `drivers` are the chips the firmware can read for this quantity. Addresses may be ranges written as `"8-119"`. A
  driver with `id: -1` is simulation only.
- `presets` (optional): named sets of values, as the position fix's GPS / RTK / motion capture.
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
| `firmware` | microcontrollers: `chip` (`esp32`, `esp32s3` or `esp32c3`, the chips LiftLab has firmware for), `chipName`, `imageId`, `boot`, `outputs`, `linkUart` |
| `pins` | microcontrollers: `out`, `inOnly`, `adc`, `i2c` [SDA, SCL], `motors` and `servos` (in order), `uart0` [TX, RX] |
| `linux` | Linux computers: `gpio`, `i2c`, `uart` {port, tx, rx}, `spi`, `camera: "csi"`, `bluetooth` |
| `body` | `size` [m], `mass` [kg], `color`; `fixedSize`, `zeroCamera` for the Pi Zero's shape |
| `groundOnly` | a computer on the ground only (the Mac) |

The ESP32 and Pi Zero `watts` come from a bench measurement:

- **Hardware:** an ESP32 DevKit (Wi-Fi off) and a Pi Zero 1.3 with a USB Wi-Fi adapter, both running LiftLab.
- **Supply:** a 1S pack through a 5 V boost converter.
- **Draw:** 0.48 A together, about 1.55 W at 5 V. Before the Pi booted it was 0.2 A, with peaks to 0.54 A.

The other boards' figures are typical published ones.

A board of a chip family the firmware doesn't support can't be flown for real. Supporting one means porting the
firmware to it, once per family.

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
