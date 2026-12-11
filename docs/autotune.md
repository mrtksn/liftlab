# Auto-tune: roll and pitch gains from the drone's own swings

`defaults/programs/position-hold-pi.json` can tune its own roll and pitch gains in flight. Press **Auto-tune** while it
hovers. For about 6–10 s it rocks the drone gently on both axes, a degree or so. From those swings it measures how the
drone answers, then designs P, I and D for each axis. The new gains fly at once. The sliders take over again if you
move a P, I or D slider, press the button during a tune, or the drone tips past 15° in the 10 s after a tune.

It lives in the Pi variant. The ESP32 only adds a relay and a gyro filter to `hover`; the analysis and the design
run in `pi()` (about 7650 of 16384 words). The ESP32's side, with the heading hold, is 3071 words: it fits an older
firmware's 3072 with one to spare, and an ESP32-S3 with the new firmware takes 7168. The ESP32-only
`position-hold.json` is 2998 words, so on an S3 with the new firmware the tune could move into it too
(docs/fc-runtime.md, "How big a program can be").

## Why the sliders' gains wobble

`hover` is an angle loop, P and I on the angle error, and D on the gyro's turn rate. In effect that is a P-only rate
loop with no phase lead. The default sliders (P 0.9, I 0.25, D 0.08) on the bench drone have a peak sensitivity
Ms ≈ 2.7. Add about 15 ms of delay (slow ESCs, a filtered gyro, a busy link) or slower motors, and the loop goes
unstable: the drone oscillates and then goes out of control. Gains that suit one drone don't suit another, so the
tune measures the drone it is flying.

## How it works

1. **Listen** (0.5 s, `tuneListen`). It is still on your gains and measures the gyro's noise. The relay's dead band
   is 3σ of that noise (at least `tuneBand`, at most a third of `tuneRate`). If the drone is already wobbling, it
   starts with the biggest push.
2. **Swing** (`relayAxis` on the ESP32, both axes at once). This is an Åström–Hägglund relay with hysteresis on
   x = `tuneLevel`·angle error − turn rate. It pushes one way until x crosses the band, then the other. The angle
   term keeps the drone near level while it swings. The integrator holds its hover value, and so does the yaw
   correction: yaw answering the swings made the roll model 15 % off. For each whole cycle the
   ESP32 sums Fourier terms of x and of the push at the swing frequency ω and at 3ω. It accepts the cycle only if
   its period is within 15 % of the last one. The Pi (`tuneAxis`) adjusts the push until the swing is near
   `tuneRate` (0.4 rad/s) and averages `tuneCycles` (6) good cycles.
3. **Model** (`tuneModel`). The two points give the axis as rate = b·push / (s(1 + sT))·e^(−sL):
   - T, the motors' lag, comes from the phase at 3ω against the phase at ω. The delay cancels out of
     p3 − 3·p1 − π = 3·atan(ωT) − atan(3ωT).
   - L, the delay, is the rest of the phase at ω.
   - b, the control power, comes from the size at ω.

   Cycles that don't repeat (spread over `tuneSpread`) or an odd model (T ≥ 0.25 s, L ≥ 0.1 s) stop the tune, and the
   gains stay as they were.
4. **Design** (`tuneGains`, `tuneSearch`, `tuneCost`).
   - The starting point puts 60° of phase margin and 2.5 gain margin on the model.
   - A pattern search over [P, I, D] then minimises the angle error after a 1 rad/s knock plus a steady load
     (`tuneLoad`) in a simulation of the model, delay included.
   - It must keep Ms ≤ `tuneMs` over 95 frequencies, and the knock must die away.
   - The search takes one step per Pi tick, so the Pi never misses its 100 Hz.
5. **Fly** the gains (`useTuned`, `rollP` … `pitchD` from the Pi). For 10 s (`tuneWatch`), a tilt past `tuneSafe`
   (15°) gives the sliders back.

The gyro now passes two first-order low-pass stages at `gyroHz` (80 Hz) on the ESP32, for the tune and for normal
flight. Set it to 0 to turn the filter off.

## Using it

1. Hover: **Start hover**, then throttle up to a hover. Flying free over a soft floor works best. A tether works only
   if it stays slack.
2. Press **Auto-tune**. On the ground it refuses: "autotune refused: hover first".
3. Watch the console:
   - `autotune: gyro noise …`
   - `autotune roll model: b T L w …` and the same for pitch
   - `autotune roll: P I D …`, `autotune pitch: P I D …`
   - `autotune done in … s`
4. **Keep the tune.** The gains live in the Pi program's memory, and a restart forgets them. To keep them, copy the
   six numbers into the constants `rollP rollI rollD pitchP pitchI pitchD`. The console prints them after
   "to keep them". With `rollP` and `pitchP` above 0, the program starts on those gains ("the kept gains fly").
5. **Back to the sliders.** Move P, I or D, or set the six constants back to 0.

Press the button again during a tune to stop it. A tune also stops if:
- the hover stops;
- it takes longer than `tuneTime` (25 s);
- after the first second, the drone tilts past `tuneTilt` (20°).

In each case the sliders fly.

## Constants

| constant | default | meaning |
|---|---|---|
| `tuneListen` | 0.5 s | time spent measuring gyro noise first |
| `tuneBand` | 0.05 rad/s | smallest dead band of the relay |
| `tuneRate` | 0.4 rad/s | the swing it aims for |
| `tunePush`, `tunePushMax` | 0.02, 0.12 | the relay's first and largest push (motor mix units) |
| `tuneLevel` | 2 | how strongly the relay pulls the angle back to level |
| `tuneCycles` | 6 | good cycles averaged per axis |
| `tuneTime` | 25 s | longest a tune may take |
| `tuneTilt` | 0.35 rad | tilt that stops a tune |
| `tuneMs` | 2 | largest peak sensitivity allowed: lower is steadier, higher is snappier |
| `tuneLoad` | 0.03 | the steady load in the design's test; more gives more I |
| `tuneEvals` | 160 | the design search's budget per axis |
| `tuneSpread` | 0.2 | how much the cycles may differ |
| `tuneWatch`, `tuneSafe` | 10 s, 0.26 rad | the watch after a tune |
| `gyroHz` | 80 | the gyro filter (0: off) |
| `rollP` … `pitchD` | 0 | kept gains (0: the sliders) |

## Bench results (`tools/test_autotune.js`)

- **The bench drone as it is.**
  - Tuned in 6.4 s, swinging at most 1°.
  - Measured control power roll 523, pitch 306; the true values are 534 and 292.
  - Measured lag 0.029 and 0.031 s (true 0.03).
  - After a knock: worst 3.8°, 0.43° a second later. The sliders give 4.7° and 0.65°.
- **15 ms more delay.**
  - On the sliders a knock leaves it wobbling at 13.9° a second later.
  - The tune measures 16.7 ms and 16.3 ms of delay.
  - On the tuned gains it hovers within 0.8°, and a knock settles to 0.7°.
- **Safety.**
  - It is refused on the ground.
  - The button stops it.
  - A slider move gives the sliders back.
  - A 19° knock just after a tune gives the sliders back, still armed.
  - Swings that don't repeat leave the gains alone.
  - Kept gains fly from the start.

Outside the tests, the method was also tried with slow motors (0.06 s), delay and slow motors together, and gyro
vibration of 0.2–0.4 rad/s. With vibration it either tunes or fails safe.

A taut tether pulls on the drone, and the model has no term for that. With slow motors and delay as well, about 8° of
lean remains, which is the most a P-only rate loop can do.

## Where it comes from

- **Relay feedback.** Åström and Hägglund's relay auto-tuner. Each cycle is analysed in the frequency domain rather
  than from the period and amplitude alone, as in Fourier-based relay identification. A swing at 3ω gives a second
  point on the curve, so lag and delay can be separated. A relay closed around an integrating plant is used in
  multirotor relay tuning: [MDPI Drones](https://www.mdpi.com/2504-446X/7/9/556) and the
  [relay-with-integrator paper](https://onlinelibrary.wiley.com/doi/10.1002/rnc.6680).
- **PX4's auto-tune.** It excites with pulses, fits an ARX model by recursive least squares, and places poles
  ([docs](https://docs.px4.io/main/en/config/autotune_mc.html)). Fitting a model and designing from it is the
  approach here too. This tune's design step is a search under a robustness limit instead of pole placement.
- **ArduPilot.** [AutoTune](https://ardupilot.org/copter/docs/autotune.html) twitches each axis and steps its gains.
  [QuikTune](https://ardupilot.org/copter/docs/quiktune.html) doubles a gain until the drone oscillates, then backs
  off 60 %. Both search on the real drone. Here the search runs on the model, so the drone only makes small swings.
- **Robustness limit.** Peak sensitivity Ms, as in MIGO-style PID design (Åström, Panagopoulos and Hägglund): 1.4
  is conservative, 2.0 is the usual middle. See also [arXiv 2010.02645](https://arxiv.org/abs/2010.02645) on
  data-driven tuning under a robustness limit.

## Next

- **Rate D.** The biggest gain left is to add rate D, phase lead on the turn rate, to `hover`. This is what stops a
  slow or delayed drone wobbling. The design would then search over four gains.
- **Presets.** Steady, normal and agile are the same model with a different `tuneMs`, about 1.5, 2 and 2.5, and
  `tuneLoad`. The model is kept (`st.tuneR`, `st.tuneP`), so a preset button can redesign in under a second without
  swinging again.
