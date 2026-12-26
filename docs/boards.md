# Real board support

The Computers tab offers an installation path for every listed board, but physical firmware supports fewer task and device combinations than the simulator. Microcontroller binaries are specific to the chip; changing a simulated board never makes another chip’s binary compatible.

| Board | Installation | PWM outputs | Encoders | Motor buses | Default control loop |
| --- | --- | --- | --- | --- | --- |
| ESP32 | Browser flashing: the flight controller, or a link's radio | 16 | 8 | serial, CAN | 1000 Hz |
| ESP32-S3 | Browser flashing: the flight controller, or a link's radio | 8 | 4 | serial, CAN | 1000 Hz |
| ESP32-S3 Super Mini | Browser flashing: the S3's firmware | 8 | 4 | serial, CAN | 1000 Hz |
| ESP32-C3 | Browser flashing: the flight controller, or a link's radio | 6 | None | serial, CAN | 250 Hz, single core |
| Pi Zero / Zero 2 W / Pi 4 | Step-by-step guide (`~/liftlab`) | None | None | None | the program's slow part |
| Mac or PC | `python3 wifi_bridge.py` (Ground → Links) | None | None | None | None |

A propeller's motor and a servo take one PWM output each, a gear motor's bridge one or two, a motor on a bus none ([the joints' motors](hardware-wiring.md#joints-motors)).

The flight firmware runs the design's program (its `tick`) and drives PWM ESCs, brushed MOSFET outputs and servos. The Pi's `dfb_pi` runs the program's slow part (`pi`), the flow camera and the link.

| Capability | Browser simulation | Physical implementation |
| --- | --- | --- |
| IMU, barometer, compass | Simulated measurements | The flight board's I²C drivers; built-in profiles or rebuilt custom C |
| Optical flow | Simulated measurements | A camera on the Pi (`dfb_flow`) |
| ToF rangefinder | Beam distance | The flight board's I²C, or the Pi's |
| GPS | Simulated measurements | None |
| Motors, servos, gear motors, motors on a bus | The flight board's | The flight board's |
| Latches | The simulator's buttons | None |
| Custom C sensor source | Saved and exported; not executed | ESP-IDF rebuild for the matching chip |

## Connections

The firmware takes its settings over the board's USB-to-UART connector (CP210x/CH340/FTDI), an external 3.3 V USB-to-UART adapter, or, on an S3 or C3, the chip's own USB port. Any of them also flashes it. Programs don't go over USB: the FC lab sends them through the Pi.

| Chip | UART0 TX → adapter/Pi RX | UART0 RX ← adapter/Pi TX | Default I2C SDA, SCL | Suggested motor pins |
| --- | --- | --- | --- | --- |
| ESP32 | 1 | 3 | 21, 22 | 25, 26, 27, 14 (then 32, 33, 4, 13) |
| S3 | 43 | 44 | 17, 18 | 4, 5, 6, 7 |
| S3 Super Mini | 43 (`TX`) | 44 (`RX`) | 8, 9 | 4, 5, 6, 7 (then 10–13) |
| C3 | 21 | 20 | 0, 1 | 4, 5, 6, 7 |

**ESP32-S3 Super Mini.** A 22.5 × 18 mm board with the bare ESP32-S3FH4R2: 4 MB flash and 2 MB PSRAM inside the chip (LiftLab's firmware doesn't use the PSRAM). It runs the S3's firmware.

- **Edge holes:** 5V, GND, 3V3, TX, RX and GPIO 1–13. The suggested pins are all here, so a quadcopter needs no back pad: I²C on 8 and 9, motors on 4–7, the battery divider on 1 or 2, the Pi on TX and RX.
- **Back pads:** GPIO 14–18, 21, 33–42 and 45–48, to solder wires to. The pinout shows them under the edge holes.
- **USB:** its USB-C socket is the chip's own USB, apart from TX and RX. It can stay plugged in while the Pi is wired.
- **Not offered:** GPIO 3, 45 and 46 (they set how the chip starts), 33–37 (the S3's firmware keeps them for modules whose PSRAM needs them) and 48 (the RGB light on these boards).
- **B+ and B-:** for a single 3.7 V lithium cell. LiftLab's power view doesn't model this input: it feeds a board through its 5V pin.

Boards sold under this name vary. Compare the print on yours with the pinout, and edit the pinout if it differs.

Connect grounds. Do not drive UART pins from a USB adapter and Pi at the same time. The installer maps motors by name and validates chip/output limits and duplicate pins when sending hardware settings. Send wiring first, allow reboot, and verify it with `show`. Keep MOSFET motor power disconnected until the board runs the intended driver settings. Defaults are conservative DevKit profiles: check the exact module schematic, especially PSRAM and onboard peripherals. On ESP32 WROVER, 16/17 belong to PSRAM; change servo and ground-controller wiring accordingly.

A freshly flashed board (or one whose saved wiring was refused) drives **no** motor or servo pin: the suggested pins above are only offered by the installer and printed at power-on. Nothing is driven until `motors=`/`servos=` are sent, saved and the board restarts. A board flashed with firmware from before this change keeps whatever wiring it saved, including the old default ESC pulses on the suggested pins (1000 µs at 400 Hz: a 40% duty cycle on an H-bridge or MOSFET input).

**Which build, which chips.** `version` makes a board answer `firmware COMMIT CHIP ROLE`; the install dialog asks on Connect and compares it with the page's `firmware/manifest.json` (same build, another build, another chip or role, or firmware from before version reporting). `scan` (flight firmware, disarmed) lists every address answering on the sensors' I²C bus with what usually sits there: 0x1E is an HMC5883L, 0x0D a QMC5883L (no driver yet), 0x68/0x69 the MPU-6050 family, 0x76/0x77 BMP280/BMP180. A GY-87's compass answers only once the IMU driver has turned the MPU's bypass on.

**Acceleration readings (requires rebuilt flight firmware; absent from build 038dec0).** In step 3's console, connect and send `accel` while disarmed. It reports the latest successful sample's X/Y/Z acceleration in m/s², vector magnitude in g and age, in the physical sensor's axes. Gravity is included: stationary magnitude should be approximately 1 g; turning the board changes the axis components. LIS3DH works without a gyro or an uploaded airframe. No new I²C transaction is made by the command; missing, failed, nonfinite or older-than-100-ms samples report an error. Send the command again for another sample. It does not update the 3D attitude estimator, which needs a gyro.

### Pi command network

`dfb_pi` opens UDP port 14560 on all IPv4 interfaces by default. It accepts text commands (docs/pi-suite.md) without authentication or a sender allowlist. The generated service uses this behavior too. `--port 0` binds an arbitrary port; it does **not** disable this listener. Temporary mitigation: restrict inbound access with the Pi's firewall/network isolation before running physical actuators. Follow-up: a loopback default, explicit LAN opt-in, a disable option and authenticated remote control. Native `dfb_ground` already defaults its separate UDP port 14561 to loopback and can disable it with `--port 0`.

## Building and validation

With ESP-IDF 5.3.2 activated, run `sh tools/build_firmware.sh`. It builds both roles for each chip, writes `firmware/<chip>-<role>/`, and records offsets, sizes and SHA-256 in a version-2 manifest. It leaves sdkconfig/build products in `/tmp/liftlab-firmware-build` by default (`BUILD_DIR` overrides this). Rebuild firmware after changing C hardware profiles; original-ESP32 binaries cannot be reused for S3/C3. The installer also checks image chip IDs for locally selected files.

Run `node tools/test_board_install.js` for manifest/image/wiring checks. `.github/workflows/firmware.yml` builds the six ESP bundles when the firmware source changes (uploaded with their manifest as the `firmware-COMMIT` artifact, and a warning when the checked-in ones are stale); `.github/workflows/tests.yml` builds the host programs on Linux and runs the unit, wiring, agent and driver checks on every change. It does not currently run the native flight/navigation/runner/ground behavioral suites, and it doesn't commit the bundles: source changes need those bundles committed before Pages can serve new firmware; see [deployment](deployment.md). `node tools/test_usb_view.cjs` (Playwright) checks the install dialog's version comparison and the USB 3D view against a mock serial port, including a 32,000-line serial flood, UI timer progress, command replies, bounded console history and reopening the dialog during a pending log update.

The installation console keeps the latest 400 messages, truncates displayed lines beyond 2048 characters and batches rendering every 100 ms. Command replies and telemetry are processed independently of that display batching. A board's repeated sensor errors or restarts still need diagnosis; console flood protection does not establish that the board is healthy.

Local compilation and browser tests do not establish flight stability, sensor compatibility or timing on a physical board. Bench-check outputs and loop timing with props removed before flight. The [2026-10-06 review](review-2026-10-06.md) records two repeatable macOS navigation test failures and the current installer/diagnostic gaps.

Configure saved pins, sensor profiles and custom C drivers in Computers → Hardware wiring. See [hardware wiring and drivers](hardware-wiring.md).
