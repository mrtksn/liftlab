# Flight logs

The drone's Pi (`dfb_pi`) records each flight in its memory, and LiftLab takes the logs down: **Flight → Flight log**.

- **What's in it:** the flight controller's telemetry (sensors, outputs, what the program shows), every knob, the Pi's
  program, the flow camera's readings, the Pi's rangefinder, the power monitor, log lines, messages and commands. The
  camera's pictures too if turned on: grey, 80 × 60 or 160 × 120, 1 to 10 a second.
- **When:** each run is logged by itself, from Run until 3 s after it stops (Log every run), or by hand (Record now: until you stop it, or
  3 s after the run in it stops, so what follows doesn't roll the flight away).
- **Where:** in the Pi's memory only, never on the SD card and never in swap. Switching the drone off or restarting
  `dfb_pi` empties it, so download first.
- **How much:** 10 MB unless set otherwise (Max size, up to 200 MB). When it's full the oldest part rolls off. The card
  says how many minutes fit. `dfb_pi --log-mb N` sets what it starts with; 0 turns logging off.

**Download** brings the log into the page (On this page), to replay. It waits until Arm is off: in flight the link is
the drone's. **Save** beside it writes it to the disk as a zip: the browser's Save dialog, where it has one (Chrome,
Edge), to the file you choose; elsewhere a download. **Open a log…** reads a zip again, on any computer, with no drone.

## The zip

| File | |
|---|---|
| `flight-controller.csv` | state, sensors (the IMU chip's axes), outputs as sent, what the program shows |
| `pi-program.csv` | what the Pi's program sets and shows |
| `knobs.csv` | every knob, a row when one changes |
| `flow-camera.csv`, `rangefinder.csv`, `power.csv` | each reading |
| `messages.txt` | log lines, messages, commands |
| `camera/*.png`, `camera.csv` | the downward camera's pictures, and each one's time and exposure |
| `camera-1/*.png`, `camera-1.csv`, … | the same of the Pi's other cameras, each by its number |
| `program.json` | the program that flew (the FC lab opens it) |
| `log.json` | about the log |
| `flight.liftlog` | the records as the Pi wrote them: what LiftLab reads back |

Times are in seconds from the log's start, as the Pi heard each thing.

## Replay

**Replay** plays a log in the simulator, with the bar over the view to pause and jump. It disconnects from the drone first.
With **Navigation** on, the log's pictures (of all the Pi's cameras; a stream isn't in the log) are mapped as they would have been in flight ([the live map](map-navigation.md#the-live-map)).

- **As it flew:** the 3D drone, airframe, gauges, charts, the Control tab and the camera's picture show the log; Surroundings stitches the floor from the pictures, as it does live.
  The attitude is reckoned as on the live link. The height is the rangefinder's, or the barometer's where that reads
  nothing. The position is integrated from the flow camera, so it drifts; without good flow it stays where it was.
- **Fly its inputs:** the simulated drone gets the same switches, sliders, buttons, Run and Stop at the same moments,
  with the design's program as it is now. Knobs the program no longer has are left out, and the card names them.

## How it works

`runner/pi/flight_log.h` is the recorder; its header comment has the records and the datagrams (`'l'` and `'L'` on the lab
port, 14562). The bridge relays them unchanged. A page sends the Pi a note with the program and the design's motors and
IMU mounting, so a log explains itself on another computer.

`js/flight-log.js` reads logs and makes zips, `js/flight-log-ui.js` is the card and the download, `js/log-replay.js` the
replay. Tests: `runner/pi/test_flight_log.c`, `runner/pi/test_rt_lab.c`, `tools/test_flight_log.js`, and
`tools/test_flight_log_live.cjs` (a browser, the bridge and a real `dfb_pi` with a fake flight controller).
