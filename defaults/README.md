# What LiftLab ships with

Change these files to change what a new design, a new browser or your own copy of LiftLab starts with. A design keeps its
own values. After a change, run `python3 tools/stamp_ui_assets.py`: it packs everything but the programs and maps into
`js/defaults-data.js`, which the pages load.

| File | What is in it |
|---|---|
| `index.json` | The lists: programs, maps, layouts (in the order the menu shows them), the functions a new program starts with. `drive` names the program a robot that drives starts with |
| `programs/*.json` | Flight programs, as the FC lab's Save exports them. The list's `name` and `about` are what Load shows; `fresh` (Blank) keeps nothing of the person's unless they tick it |
| `maps/*.liftlab-map.json` | Built-in maps that come as files, as the Map editor's Export… makes them ([docs/maps.md](../docs/maps.md)). The list's `about` is what the Map tab shows |
| `layouts/*.json` | Robots to start from. `speeds` says how far the keys push the sticks (as in `settings.json`), where it has its own. `comps` is the list of parts as a design file has it; `frameShape` is the frame's size, material and arms (without it: LiftLab's usual box); `esc` names an ESC type in `hardware.json`; `program` names the program in `index.json` it starts with (without it: the flight or the driving program, by what it has); `boards` are its computers and `wiring` gives a part's chip or pins, by the part's `id` (`board`: the board's own, as its battery's ADC) |
| `hardware.json` | ESC types: signal rate [Hz], pulses [µs], cells |
| `types/index.json`, `types/{boards,sensors,motors,latches,wheels,power,radios,materials}/*.json` | The devices: what each is, its settings, pins and drivers, and its behaviour, in code ([docs/types.md](../docs/types.md)). Your own are made in Computers → Library… |
| `settings.json` | See below |
| `view-buttons.json` | The buttons on the 3D view: the presets (each has a Full and a Phone arrangement), what LiftLab adds to a program's sticks and its Arm, Take off..., the keys, the colours to pick from. See [docs/view-buttons.md](../docs/view-buttons.md) |
| `jobs.json` | The jobs a drone's computers do: what each is, how quickly it must react, what it needs, what it sends to which other job, what runs it for real (`start`: the program of `programs` that is started for it) and what only the simulator does; the setups LiftLab comes with (each person can change, remove and add their own); the ready jobs of the library, with their code, and the pictures a job may have ([docs/jobs.md](../docs/jobs.md)). See [docs/who-does-what.md](../docs/who-does-what.md) |
| `daylight.json` | Daylight and weather on the 3D view: the hour and the weather it starts with, where the sun stands, the marks on the time slider, the sky's colours by the sun's height, each weather, and what "From the map" makes of the environment. See [docs/daylight.md](../docs/daylight.md) |
| `site.json` | Where this copy of LiftLab lives: its address, its repository, the visitor counter (empty: none), the bridge's address and the pages it lets in, the drone's address and ports |

`settings.json`:

- `speeds`: the fastest at each speed: `h` sideways and `v` up [m/s], `yaw` turning [deg/s], `stick` how far a key moves a program's stick (0 to 1). Each design can have its own (the ⚙ beside Gentle, Normal, Sport).
- `overView`: a card over the 3D view [px]: `margin` from the view's edges, `gap` between two, `snap` how near it jumps to them, `share` of the view's width a picture takes at first, within `width`; `read` the least width of the others at first; `least` how small one gets, `step` an arrow key's, `off` how far off the view it goes back to its tab
- `contact`: what touching does: `stiffness` [N/m] and `damping` [N·s/m] of a point of a robot, `grip` what a part holds before it slips, as a share of what presses on it (a part or a wheel may have its own); `loose` the same two for things that came off, for each kg they weigh; `between` the grip of two robots on each other
- `structure`: how a frame bends that a design doesn't describe: its `arms` and its `rods` (`shape` `tube` or `bar`, `d` and `wall` or `w` and `h` [m], `material`), and `joints`, what screws and glue damp [of critical]
- `throttleKeyRate`: how fast the keys move a program's throttle [of its range a second]
- `cardButtons`: the drone card's buttons
- `motorTest`: the throttle it starts at, its step, and the range in Calibration
- `calibration.imu`: `minTilt`, `noseUp`, `within`, `upsideWithin`, `againWithin` [deg]; `maxOff` and `span` [of 1 g]; a pose in the hand: `hold` [s], `handTurn` [rad/s], `handShake` [m/s²], `handDrift` [deg]
- `calibration.flow`: `turned` how much turning is enough [(rad/s)²], `readings`, `fit` and `skew` of the fit, `steady` [deg], `scaleOff` a scale this far off is another one, `quality` worst picture, `giveUp` [s], `apart` design and program may disagree by [deg]
- `ai`: the services offered, and the one picked at first
