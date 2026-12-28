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
| `shape` | `pill` (when it isn't said), `rounded`, `square`, `circle` |
| `color` | A colour of the design (`good`, `bad`, `accent`...) or `#rrggbb`. The text on it is black or white, whichever reads better |
| `confirm` | Press twice: `always`, `drone` (only when it goes to the real drone) or `never` |
| `hint`, `icon` | `true`/`false`: show its key (when it isn't said: on the pads only); `false`: leave its icon out |
| `cmd`, `to` | The text of a command; what a slider is set to |
| `or` | What it does instead, when the program can't do its own: ← turns a robot that doesn't go sideways |

`sets` names what belongs together, by what the buttons do. Neighbours of one set, in the row at the top or side by side on the view, are drawn as one, and close up when one of them has nothing to do for this robot. A button with a shape or a colour of its own stands alone, and while they are arranged all do.

## What it can do

**What the flight program does.** The program's panel (the FC lab's Panel) says which controls there are, their names and their groups; LiftLab has none of them written in. A button works one by its name (`knob:NAME`: a button is pressed, a switch turned, a slider set to `to`), or by its part in flying, so that it fits every program:

- The sticks, while held: the panel's sliders with a `stick`. The same buttons and keys fly a drone and drive a rover: ahead is
  `pitch`, turning `yaw`, sideways `roll`. What the program has no slider for (a rover: up and down) isn't shown.
- `arm`, `fly`, `hold`, `home`: the control the panel marks with that `pilot`, whatever its name.

A program can put its own on the view: a button or switch with `"view": true` in its panel (Strider's Show and Hop) gets a row above the others in the middle. Once you arrange the buttons yourself, yours are what there is.

The sticks and these parts are in the configuration's `flight`, where more can be added:

| Field | |
|---|---|
| `stick`, `way` | The sticks it moves, and which way (-1 to 1) |
| `pilot` | The panel's `pilot` it stands for. Its title is the program's label |
| `title`, `name`, `axis`, `about` | Its title, its name in lists, what a label beside it says, what it does |
| `on`, `confirm` | Its title while on; when it is pressed twice |
| `runs`, `after` | It runs the program first; what must be on before it |
| `else` | `flyTo`: the simulated drone is flown there when the program can't |

Under **Does**, a button's settings link to its control on the panel and to the functions that read it, in the FC lab.

**LiftLab's own** (`VB_FN`): `run`, `stop`, `goto` ([a click on the view sends it there](map-navigation.md)), `navigate` ([Navigation](map-navigation.md#the-live-map)), `latch`, `cmd` (text to the drone's Pi), `level:NAME` (`speeds` in `defaults/settings.json`), `speeds`, `pause`, `reset`, `poke`, `record`, `replay`, `speed:0.5`, `edit`, `follow`, `chase`, `center`, `proj`, `nextview`, `view:top|front|right|iso`, `sound`, `float`, `torque`, `layer:KEY` (one thing the view draws) and `label` (text only; without a name it says what the sticks around it do).

A button whose function isn't there now (the program has no Arm, no drone is connected) hides, and while the buttons are edited it shows dimmed with the reason.

## Room

The buttons at the sides keep their place. Where the view is narrower than the one they were arranged in, those in the middle at the bottom move up over them together. The banners, the latches and the replay's bar take the lowest place free of buttons.

## Kept

In this browser, under `liftlab.view-buttons`: the buttons of the Full and of the Phone layout, each only once changed (an untouched layout follows LiftLab's preset), the changed keys, and the presets saved. Keys belong to functions, not to buttons.

`node tools/test_view_buttons.cjs` checks all this in the browser.
