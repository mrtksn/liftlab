# Jobs of your own

A **job** is work beside the flight program: slow down near things, watch the battery, look for shaking. It takes values, gives values, and may set the flight
program's controls. It runs on the drone's Linux computer or on the ground, and the **Architecture** (Computers) says which.
The simulator runs it too, and the same code gives the same numbers in both.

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
Delay can't be squeezed: a job may not go where it would act later than it must. The map's pictures fit in what is left: first fewer, then smaller, down to `liveMap.least`
(`defaults/settings.json`).

When the radio turns out slower than reckoned, nothing queues up: only the newest of each group waits, and they take turns with the telemetry.

**When that one isn't heard**: a job may have a **stand-in**, a second computer that runs it too. Its values count while the first isn't heard, and until the first has been back for a second.

## On the real drone

Moving a job moves its code. With a drone connected, LiftLab sends each computer what the design has there, compiled, and that replaces what it had. It goes
by itself after every change, but:

- only while the drone runs this design's flight program (the job's controls and values are that program's);
- only with the motors stopped. In flight what runs runs on, and the change follows once it has landed. (A program without `cover` doesn't say when it flies: press **Stop motors** first.)
- to the Linux computer that talks to the flight controller, or to the ground computer. Another board's jobs run in the simulator only.

**It lets go by itself.** The controls a job sets count for half a second after they were last said, so a job program that ends or hangs gives them back to you. The flight
program's cover for a lost ground stays as it was: a job never keeps the drone flying. But one that runs on the drone goes on without the ground, a stick it moves included.

**Installed programs.** A job can be done by a program of yours instead of a function: it reads what the job takes as lines of JSON, and answers what it gives. In Python:

```python
from liftlab_job import run

def work(st, s, knobs, dt):
    if s['near'] is None: return {'speed': None}      # None: the control stays as you have it
    return {'speed': min(4, s['near']['nearest'])}

run(work)
```

Each computer has a list of the programs that may be started on it, `programs.conf`. A page can name one of these, and nothing else. A program that ends is started again,
later each time. `runner/jobs/example_job.py` is on both lists, as `python-example`.

LiftLab's own jobs start their programs the same way: Room Survey starts on this computer when a drone connects and a job needs it, and stops when none does. One you
started yourself is used, and left alone. If it isn't installed, the job in the Architecture says how.

| | where |
|---|---|
| What a computer runs: its functions, turns, stand-ins | `runner/jobs/jobs_core.c` |
| Around it: the line, the programs, what it keeps for its next start | `runner/jobs/dfb_jobs.c`, one on the drone (the service `jobs`), one on the ground (started by the bridge) |
| The messages | `runner/jobs/jobs_wire.h` |
| At the drone's end: its values, the controls | `runner/pi/jobs_tap.h`, in `dfb_pi` |
| The page's end: what to send where, how each does | `js/job-link.js` |
| The programs that may be started | the ground: `runner/ground/programs.conf`, yours in `~/.liftlab/programs.conf`. The drone: `~/liftlab/programs.conf` |

An older drone knows no jobs: LiftLab says so, and **Install…** brings it up to date.

Tests: `node tools/test_own_jobs.js` (the model, the simulator), `node tools/test_jobs_run.js` (the same numbers as the page, a lost link, stand-ins),
`node tools/test_jobs_drone.js` (the page, the bridge, the drone's programs, a stand-in for the ESP32), `python3 tools/test_link.py jobs` (over a slow radio).
