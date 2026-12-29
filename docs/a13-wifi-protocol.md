# A13 camera board (KL-908) Wi-Fi protocol

Decoded on 2026-10-21 from the stock iPhone app talking to the A13's
`KL15-D-V6` camera board. Capture: `captures/a13_app_1.pcapng` (iPhone mirrored
with `rvictl`, ~2 min, the bench rig had no motors connected).

## What the board can do for another drone (2026-12-28, original firmware)

| | |
|---|---|
| Video to a phone or Mac | works |
| Sticks, take-off and Stop out of the TX pad (115200 baud) | works, seen only with the flight board connected |
| Our own data up: ten spare bytes in each stick packet, about 180 bytes/s | works |
| Motion numbers out of the TX pad, 25 a second | react to movement; direction and scale not proven |
| Our own data down, through the RX pad | six guessed packets: nothing came out over Wi-Fi |

The Wi-Fi has no password: anyone near can send take-off or Stop. A flight controller of ours should obey only packets that carry
a secret in the spare bytes.

Next, none of it done: slide the board a known length and compare; join the board's Wi-Fi with the ESP32 and see whether it reaches the
phone or Mac, as a way down; find out why TX carries no sticks without the flight board; read the firmware through the debug port.

## The chip (found 2026-12-28)

The KL-908 is a Taixin **TXW81x**: the chip SDK lists `PACK_KL908` (0x07), a QFN48 variant of the TXW816 with
its own 1.8 V regulator. C-SKY CK803 core, Rhino RTOS. The firmware is built on Taixin's FPV SDK
([a public copy, 2.5.x](https://github.com/divadiow/txw81xcam)): its RTSP server (`sdk/app/spook`) has the same port
7070, path `/webcam` and session description, line for line, as our capture, and the same session IDs, which only
count upwards (`E6E7E8…`).

- **Way in:** a two-wire debug port (3.3 V): clock PA10, data PA9 on two other TXW81x boards. Reads the flash through
  the chip, on a running board, so no clip and no desoldering. On ours it has labelled pads on the back: `TCLK` and `TMS`
  (clock and data), beside `EN`, `GND` and `3V3`. Not tried yet.
- **Reader:** an [ESP32-C3 programmer](https://github.com/DIGIALLL/txw81x-jtag2-esp32c3), or a Blue Pill as CK-Link.
  Tried by others on 1 MB flash; ours is 512 KB. Some firmware needs its watchdog turned off first (`--wdt-off`).
- **Log:** serial, 115200 baud on some boards and 921600 on others.

## Network

| What            | Value                                           |
|-----------------|-------------------------------------------------|
| Board address   | `192.168.1.1`, open 2.4 GHz access point        |
| DHCP            | clients get `192.168.1.100`+, **no default route** |
| Video           | `rtsp://192.168.1.1:7070/webcam`, MJPEG 640×352, RTP over UDP |
| Control         | UDP to `192.168.1.1:7099`                       |

The app also sends `ef 00 04 00` to `192.168.169.1:8800` once every ~100 ms.
That address isn't on this network; it's the app probing for a different drone
family and can be ignored.

## Control packet (phone → 7099), 21 bytes, ~18 Hz

```
idx  0  1  2  3    4     5     6    7     8   9..18  19   20
     03 66 14 ROLL PITCH THROT YAW  FLAGS 02  00…00  CHK  99
```

- `03` is the packet type, `66` … `99` frame the payload, `14` (= 20) is its length.
- Sticks are unsigned bytes, centre `0x80`, range `0x00`–`0xFF`:
  - ROLL: left < `80` < right (seen `5b` left, `a7` right)
  - PITCH: back < `80` < forward (seen `5c` back, `a8` forward)
  - THROT: down < `80` < up (seen `00` bottom, `f8` top); the app's throttle stick
    self-centres, so `80` means "hold altitude", not "motors off"
  - YAW: left < `80` < right (seen `0c` left, `f1` right)
- FLAGS: `01` = take off, probably also land (the app has one button for both), `02` = the app's red **Stop** button.
  The app holds a flag for ~1 s, then returns to `00`; both at once give `03`.
- Byte 8 is a second set of flags, always `02` here: hold height.
- CHK = XOR of bytes 3–18.

Neutral packet: `03 66 14 80 80 80 80 00 02 00 00 00 00 00 00 00 00 00 00 02 99`

### The same packet in other apps

This is the long ("GL") packet of the RC UFO / KY UFO apps, taken apart in
[turbodrone's notes](https://github.com/marshallrichards/turbodrone/blob/main/docs/research/cooingdv.md).
Its flags, none of them tried on our board:

| Byte | Bit  | Meaning there |
|------|------|---------------|
| 7    | `01` | take off **and** land (one button) |
| 7    | `02` | **emergency stop** |
| 7    | `04` | gyro calibration |
| 7    | `08` | flip |
| 7    | `10` | light |
| 8    | `01` | headless |
| 8    | `02` | hold height |

We first read `02` as land. On 2026-12-28 the app's buttons were pressed one by one with the wire recorded: `02` is **Stop**, and
there is no separate land. What the flight board does on each has not been watched with motors yet.

## Other phone → 7099 packets (2 bytes)

| Bytes   | Meaning                          |
|---------|----------------------------------|
| `01 01` | heartbeat, once per second       |
| `06 02` | switch to camera 2               |
| `06 01` | switch to camera 1               |
| `08 01` | sent once when the app leaves the flight screen or quits (goodbye) |

After a camera switch, the app re-opens the RTSP stream (new RTP ports).

## Board → phone (7099)

A constant 11-byte status packet, `65 02 31 46 31 46 00 00 00 00 00`, about
once per control packet; it never changed during the capture. The first byte, `65` (101), is the model number the
apps use to choose the long packet. In the apps, byte 2 `4d` or `58` announces a photo or video taken. The rest is unknown.

## Not yet known

- What the flight controller does when control packets stop (failsafe).
- Whether the other apps' flip, headless, light and calibration flags work here. A second capture
  (`captures/a13_app_2.pcapng`) of the app's other buttons showed no new bytes:
  only sticks, take-off, Stop and `08 01`. These features may be missing from this
  app, or handled inside the app without telling the board.
- Whether the status packet reports battery or anything else.

## Flying it from a Mac

`tools/a13_pilot.py` shows the video and sends these packets from the keyboard or a gamepad
(`.venv/bin/python tools/a13_pilot.py`, on the drone's Wi-Fi). `tools/test_a13_pilot.py` checks its
packets byte for byte against the captured ones.

## Listening on the board's RX and TX pads

`tools/a13_listen.py` sends marked stick packets over Wi-Fi and reads both pads with the signal workbench's ESP32-WROOM,
to find out whether the board passes the packets on, at what speed, and whether the ten spare bytes get through
(room for our own data).

| Camera board | ESP32-WROOM |
|--------------|-------------|
| GND          | GND         |
| RX pad       | 10 kΩ → D34 |
| TX pad       | 10 kΩ → D35 |

Props off, the board on its own battery, both pads measured at 3.3 V or less first. No other wire between them.
**The way back** (`--back`): the RX pad goes to **D25** instead, which does send. The ESP32 says six short packets, each with its own
marker, and the Mac lists what comes out over Wi-Fi. Alone, the pad rests at 3.1 V. With the flight board on it, it rests at 2.8 V, and
the script refuses unless `--shared` is given: then the ESP32 holds the line only while it speaks. It can pull the line down against
the flight board (checked with pulses of 1 to 9 µs).

Result on 2026-12-28 with `--shared`, 28 times each, about 30 answers in every phase: **nothing came through.** The status packet stayed
`65 02 31 46 31 46 00…`, and nothing new appeared on TX. Only the control socket was watched. The part of the public SDK we looked
through has no code that passes serial bytes to the phone; whether this firmware listens to RX at all, only the firmware can tell.

D34 and D35 are inputs only. `--wired` listens without Wi-Fi, `--motion` shows the numbers below live, `--replay` reads a
saved run again.

### What the wires carry (measured 2026-12-28)

With no app connected:

- **TX pad:** 115200 baud 8N1, 0.1 to 3.1 V, a 14-byte packet every 40 ms (every 21 ms right after power-up). 108 of 108 packets had the right checksum.
- **RX pad:** steadily high, no data.

```
idx  0  1  2..3  4..5  6   7..8  9..10  11  12   13
     77 0e X     Y     FF  X     Y      00  CHK  99
```

- `77` … `99` frame it, `0e` (= 14) is its length; X and Y are signed 16 bit, low byte first; CHK = XOR of bytes 2–11.
- X and Y change with every packet and come twice, always equal. Probably how the picture of the down camera moves.
- **They react to moving the board:** ±78 / ±73 (X / Y) with the board moved by hand, ±25 / ±20 at rest (standard deviation of 0.1 s means). While
  moved, X and Y mostly went up and down together (correlation 0.7), so the axes may sit diagonally. Direction and scale are not proven:
  the numbers changed sign several times a second, and no slide of known length has been made.
- **They don't rest at zero.** Averages over whole recordings (packets, X, Y): 1172: −19.6, −11.7; 887: −17.5, −11.8; 2949: −1.0, −10.2;
  4431: −9.3, −5.4 (each ± about 1). Single readings scatter by 25 to 40. So the offset changes, and as a speed it would let a position hold creep.
  What moved in those recordings wasn't noted: to be measured with the board clamped still over a pattern.
- Byte 6 is `ff`, now and then `f7`, rarely `f0`, `e9`, `e2`: steps of about 7 down from 255. Perhaps how sure the measurement is.
- **RX pad with the flight board on it:** still no data, not even at power-up. It only listens, as far as we have seen.
- **The app's packets come out of TX as they are, without the leading `03`** (`66 14 … 99`, 20 bytes, same speed), between
  the motion packets. Seen 2026-12-28 with the flight board connected: neutral, take-off (`01` in FLAGS for 0.9 s), throttle, yaw.
- **Without the flight board they did not come.** With the iPhone app connected, its sticks on and the left stick held up, 68 s of
  recording had nothing on TX but motion packets (887, bytes 2–5 and 7–10 always the same, byte 11 always `00`) and
  nothing on RX. Another 88 s with take-off and sticks: the same.
  Why is not known: the flight board sends nothing the camera board could wait for. RX rests at 3.1 V without it and 2.8 V with it.
- **Our own data gets through** (2026-12-28, `a13_listen.py` from the Mac): the ten spare bytes of a stick packet, set to
  `a1b2c3d4e5162738495a`, came out of TX unchanged in every packet, with the right checksum. The board copies the packet and
  doesn't mind what is in it. At the app's 18 packets a second that is 180 bytes a second up to the drone. Not tried: a faster
  rate and longer packets.
- **A receiver must cope with this:** a whole motion packet sometimes sits in the middle of a stick packet. Take out the
  valid `77 0e … 99` packets first, then join the rest.
- **The app's other buttons send nothing to the flight board** (1607 stick packets in 5 minutes, spare bytes always zero, FLAGS only
  `00`, `01`, `02`): camera switch, photo, video and MV (picture effects). The speed button scales the sticks in the app: right stick
  fully up is `a8` at 30 %, `bc` one step higher.
- **The flight board's light:** regular blink with no app, very fast once stick packets come while it isn't upright,
  steady when it is. Take-off and Stop don't change it (no motors connected).
- With video running, the board pauses inside packets. `--record 90` joins them again and shows only what isn't motion.

## Used on the rebuilt drone (idea of 2026-12-29, not built)

Its motion numbers hold the position, the Pi's camera looks ahead for the live map, its video is a second camera for that map.

- **Video:** the live map takes a camera with its own address already (Computers → the camera → Pictures from → A video stream,
  `survey/live_cameras.py`). Room Survey on the Mac reads it, so the second Wi-Fi belongs on the Mac, not the drone. Not tried with
  this board: whether FFmpeg reads its RTSP, how late it is, and whether the motion numbers stay the down camera's while the front one is shown.
- **Pi camera ahead:** `[camera1]` with `dfb_flow --camera 1`. It then measures no flow, so the motion numbers must be good first.
- **Motion numbers:** nothing reads them yet. The flight program takes flow only as `RN_LINK_RT_FLOW` from the Pi. It needs a reader for the
  `77 0e` packets, then the flow calibration (Computers → Calibration, step 3), which works for any flow sensor. Height stays the rangefinder's.
