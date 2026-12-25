# Jobs of your own

A **job** is work beside the flight program: slow down near things, watch the battery, look for shaking. It takes values, gives values, and may set the flight
program's controls. It runs on the drone's Linux computer or on the ground, and the **Architecture** (Computers) says which.
In the simulator so far: a real drone doesn't run them yet.

**A job never drives a motor.** It can only move controls the flight program offers, inside their limits, so the flight program has the last word. A stick your hand
moves goes before any job. Commands (lift off, stop), the motor test and what the Pi's program sets itself can't be a job's.

## Make one

**Architecture → + Add → Jobs**: one from the library, or **+ New job**. The editor asks one thing at a time:

| Step | |
|---|---|
| Name | what it is called, what it is for, its picture |
| Work | a **function** (written in the FC lab), an installed **program**, or nothing yet |
| Takes | the values it needs: sensors, what the flight program shows, the floor camera, the live map, the controls, other jobs |
| Gives | its values, and the control each one sets, if any |
| Settings | its parameters: sliders in Tuning |
| Pace | runs a second (up to 100), how soon it must act, the slowest rate its values are still useful at |

The function is JavaScript as in the rest of the flight code ([fc-runtime.md](fc-runtime.md)):

```js
function slowNear(st, s, knobs, dt) {
  if (s.near == null) return { speed: LEAVE };          // nothing heard: the control stays as you have it
  return { speed: clamp(s.near.nearest, knobs.slowest, knobs.fastest) };
}
```

- `st`: its own memory between calls. `dt`: seconds since the last one.
- `s.GROUP`: the values it takes, `null` while that group isn't heard; `s.GROUP.age`: how old they are; `s.t`: seconds since it started.
- `knobs.NAME`: its settings. `C.NAME`: the flight program's constants.
- It returns every value it gives. `LEAVE` leaves the control alone. `log(…)` writes to the console.

A mistake stops that job only; the Architecture says what and where. The flight program goes on without it.

## The library

**Computers → Library…** has the kinds of jobs, computers, sensors and setups. A LiftLab one opens as your own copy; a job of this design can be saved there for other designs.
Things come onto the drone and off it in the Architecture only.

| | where |
|---|---|
| A design's jobs | in its flight program: `jobs` in the panel, their functions among its files. They travel with the design |
| Where each runs, and its stand-in | in the design: `computers.boards[].tasks`, `ground.tasks`, `standIn`, by `my:NAME` |
| LiftLab's ready ones, the pictures | `defaults/jobs.json` (`library`, `icons`) |
| Yours | this browser: `liftlab.jobs` |
| The model: what a job is, its code compiled | `js/rt-jobs.js` |
| What crosses the links for them | `js/job-plan.js` |
| The simulator's | `js/job-run.js` |
| The editor, the library's rows, the sliders | `js/job-ui.js` |

## Between computers

Every group of values has one place it comes from. A job on another computer gets only the numbers it takes, as often as it runs. When a link has no room for all of it,
they come less often, down to the slowest rate the job is still useful at; below that the Architecture says it doesn't fit. Controls and telemetry go before them, pictures after.
Delay can't be squeezed: a job may not go where it would act later than it must.

**When that one isn't heard**: a job may have a **stand-in**, a second computer that runs it too. Its values count while the first isn't heard, and until the first has been back for a second.

Test: `node tools/test_own_jobs.js`.
