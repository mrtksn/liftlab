# The buttons on the 3D view

Nothing about them is fixed. What LiftLab starts with is a preset in [defaults/view-buttons.json](../defaults/view-buttons.json); **Settings → Buttons** changes, adds and removes them. `js/view-buttons.js` has the functions, the keys and the drawing, `js/view-settings.js` the Settings panel and the editing on the view.

## A button

```json
{"id": "armBtn", "act": "arm", "at": "bc", "x": -55, "y": 110, "w": 104, "h": 34, "confirm": "drone"}
```

| Field | |
|---|---|
| `act` | What it does (below) |
| `at` | `bar`: in the row at the top right, in the list's order. Else the edge or corner it hangs on: `t`, `m` or `b`, then `l`, `c` or `r` |
| `x`, `y` | From there [px]; from the middle, to the button's own middle. So a button keeps its place as the view changes size |
| `w`, `h` | Its size [px]. In the row it is as big as its text |
| `name`, `on` | Its title, and its title while on, when they aren't the function's own |
| `shape` | `square`, `rounded`, `pill`, `circle` |
| `color` | A colour of the design (`good`, `bad`, `accent`...) or `#rrggbb`. The text on it is black or white, whichever reads better |
| `confirm` | Press twice: `always`, `drone` (only when it goes to the real drone) or `never` |
| `hint`, `icon` | `true`/`false`: show its key; `false`: leave its icon out |
| `cmd`, `to` | The text of a command; what a slider is set to |

## What it can do

`up` `down` `yawL` `yawR` `fwd` `back` `left` `right` (the sticks, while held), `arm`, `fly`, `hold`, `home`, `run`, `stop`, `latch`, `level:gentle|normal|sport`, `speeds`, `pause`, `reset`, `poke`, `record`, `replay`, `speed:0.5`, `edit`, `follow`, `chase`, `center`, `proj`, `nextview`, `view:top|front|right|iso`, `sound`, `float`, `torque`, `layer:KEY` (one thing the view draws), `knob:NAME` (a control of the program's panel), `cmd` (text to the drone's Pi) and `label` (text only; without a name it says what the sticks around it do).

A function is an entry of `VB_FN`; a button whose function isn't there now (the program has no Arm, no drone is connected) hides, and while the buttons are edited it shows dimmed with the reason.

## Room

The buttons at the sides keep their place. Where the view is narrower than the one they were arranged in, those in the middle at the bottom move up over them together. The banners, the latches and the replay's bar take the lowest place free of buttons.

## Kept

In this browser, under `liftlab.view-buttons`: the buttons of the Full and of the Phone layout, each only once changed (an untouched layout follows LiftLab's preset), the changed keys, and the presets saved. Keys belong to functions, not to buttons.

`node tools/test_view_buttons.cjs` checks all this in the browser.
