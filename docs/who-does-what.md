# Who does what

Up to three computers fly a drone: its **flight controller** (an ESP32), a **companion** on board (a Pi) and the **ground** (your computer). Each job runs on the
computer nearest to the motors that can handle it. What needs more computing runs further away, and then the drone has a simpler way of its own for when that
computer isn't heard.

| Job | Must react in | Runs on | If that isn't heard |
|---|---|---|---|
| Stay level, drive the motors, stop them | 1 ms | ESP32 | |
| Hold the place, take off, land | 0.05 s | Pi | the ESP32 lands it |
| Keep off things, find the way to a goal | 0.5 s | Pi, by a light map of the 7 m around it | the ESP32 lands it |
| Make the map from the pictures | 1 s | ground: Room Survey | the drone gives up its goal after 3 s and hovers; by the sticks it flies slowly, by the last map |
| Set it up, fly it by hand, show it | | ground: LiftLab in the browser | it hovers |

This is today's setup. A drone may have it otherwise: **Computers → Architecture**.

## Architecture

The picture has each computer with its jobs, and each link with what crosses it (the bar: how much of the link that takes). Drag a job to another computer, or pick it and choose; a computer that can't
do it says why. **Link lost** shows what the drone does when the ground isn't heard.

A **setup** is an arrangement with a name. LiftLab comes with three: the flight controller alone, with a small computer, with a strong one. **Setups** saves the arrangement shown as a new one, changes,
renames and removes any of them, and brings LiftLab's back. They are kept in this browser (`liftlab.setups`). Picking one gives the jobs to the computers there are, and adds one only if none can do them.

| | where |
|---|---|
| The jobs, what they send each other, LiftLab's setups | `defaults/jobs.json` (`driving`: a job's words for a robot that drives; `part: "pi"`: it is the program's part on the Pi) |
| Where each job is | in the design: `computers.boards[].tasks`, `computers.ground.tasks` |
| The rules: where a job may go, what a link carries, what happens without the ground | `js/jobs.js` |
| The panel and the window | `js/architecture-ui.js` |

What a move changes now: the flight controller's and the Pi's jobs decide which programs **Install…** puts where; the floor map runs on the computer that has it; and the simulator flies as arranged, with
the link's delay if the ground holds the drone's place. The flight program arms up to about 45 ms each way, so Wi-Fi, ESP-NOW and Bluetooth do, and ELRS doesn't.

A program without a part on the Pi, like the [driving program](drive-program.md), does it all on the flight controller. A job it doesn't have (keep off things)
is idle, and says so.

Jobs of your own, and what carries them: [jobs.md](jobs.md). **+ Add** and **Remove…** in the picture are where computers, sensors, batteries and jobs come and go.

## The rules

- **One line to the drone.** Everything goes through the bridge (`runner/ground/wifi_bridge.py`), over whichever radio works ([the drone link](drone-link.md)). LiftLab and Room Survey share it.
  Stop goes first, the controls next, pictures and maps when there is room.
- **The page makes nothing that flies the drone.** Room Survey hears the drone and tells it the map by itself. The page says what the drone doesn't (its size, its cameras), gives the goal, and shows
  what comes of it. It may be closed or loaded again: the map goes on, and the page finds it.
- **Nobody there, nowhere to go.** A goal belongs to the page that gave it. With that page closed, or not heard for 2 s, the drone stays where it is. The page back within 10 s, it goes on; another page
  has to send it itself. A goal nobody repeats for 3 s is forgotten by the drone, so a link that comes back never sends it off.
- **One program for every drone.** The simulated one, a flight log and the connected one say the same to Room Survey, in the same words. What is tried in the simulator is what flies.

```
LiftLab (page) ──┐                                    ┌── cameras of their own (http, rtsp)
                 ├─ bridge ═ any radio ═ Pi ─ ESP32   │
Room Survey ─────┘                                    │
     └────────────────────────────────────────────────┘
```

| | code |
|---|---|
| Room Survey's side: hears the drone, makes the map, tells it | `survey/live_drone.py`, `live_flight.py` |
| The line both share | `runner/ground/wifi_bridge.py`: `/lab` for the page, `/map` for Room Survey |
| The page's side | `js/live-map.js` |
| The Pi's side | `runner/pi/space_in.h`, `runner/nav/near_core.c`, the flight program's `nav` |

## Your own jobs, and installed programs

Jobs of your own run on the drone's Linux computer or on the ground, for real: `runner/jobs/dfb_jobs.c`, one on each. Dragging one in the Architecture sends its code to the other
computer. The programs of LiftLab's own jobs (Room Survey) start and stop with their job the same way. All of it: [jobs](jobs.md).

## Other hardware

These can be arranged, and the window marks what only the simulator does. Not built yet for a real drone:

- **An ESP32 alone.** The ground would hold its place and find its way, over a quick link; without that it stays level and lands.
- **A strong computer on board.** It would make the map itself. Room Survey's side needs no page any more, but its line to the drone still comes from the ground, and the page couldn't see that map over the radio.
- **The Pi flying home by its last map** when the ground is gone, instead of hovering.
- **Fitting the depth model to the computer**: it is the same for all. (The pictures do fit themselves to the link: [jobs](jobs.md).)
