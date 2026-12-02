# Calibration, learning and PID autotune on Pi + ESP32 (retired)

This described the old flight stack: PID control in the ESP32's C, and the Pi's airframe calibration, model learning,
autotune, spin and lift tests through `dfb_pi`'s commands (`learning`, `autotune`, `spintest`, `lifttest` …).

That stack is gone. The ESP32 runs only the runtime's program, and the Pi's `dfb_pi` is its companion: it passes the
program, its inputs and its telemetry, and runs the Pi's own program, `pi()`. Calibration, tuning and tests are now
programs too, written in LiftLab's FC IDE and flown the same in the simulator and on the drone: see
[fc-runtime.md](fc-runtime.md). The old commands answer "not any more", and the old options (`--airframe`, `--pi`,
`--tuning`, `--gps`, `--no-navigation` …) are taken and ignored with a word, so an existing `liftlab.conf` keeps
starting.

The simulator's Tune tab still runs its own measurement and autotune on the simulated drone until LiftLab's UI moves
to the runtime's programs (step 4 of the plan in [fc-runtime.md](fc-runtime.md)).
