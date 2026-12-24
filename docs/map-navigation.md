# Map navigation

## Go to a spot

**Go to** (T) on the 3D view, then a click where the simulated drone should go. The pointer shows the way it would take
and how long it is. From the ground it takes off first. It flies round what is in the way, to the floor or table clicked at the height it
flies at, or in front of a wall. Where it doesn't fit it goes as near as it can, and says how far short that is. Click
again for another spot, Escape when done. Any flight key takes over. Home, the Target fields and the AI's `goto` find
their way the same way. Only the simulated drone does this.

How it finds the way (`js/fly-to.js` `flyWay`, `js/room-route.js`):

1. The map is laid out in cells: the closed room it is in, or `extent` around the way. Whatever a surface touches is taken.
2. Clear is a cell with the drone's reach, `margin` and `allow` free on every side. `ways` are tried in turn: the roomy
   one first, then a narrower one flown more slowly.
3. The program's own limits hold: no nearer the floor than its `low` control, no further above it than its `high` one,
   over furniture too. It stays over open floor. Furniture is crossed only to reach what can't be reached without, by the
   shortest stretch and slowly, and nothing higher than `over` (0.8 m): the program tells its height from what is under it, and takes a surface that rises slowly for
   itself sinking.
4. The shortest way through those cells, pulled tight so that only the turns it needs are left.
5. It follows the line, slowing for each turn by its angle. Pushed out of the clear cells, or when the map changes, it finds another
   way from where it is.

These are settings (`routeMap` in `defaults/settings.json`): lengths in metres, speeds in m/s, `cells` the most the map has, `coarse` the
largest cell a whole room may have, `knobs` the program's names for its stick speeds and height limits.

It knows only the map: not other drones, nor things the map doesn't have. Moving objects are where they were when the way was found.

## The live map

**Navigation** (N) on the 3D view, then take off. The room is mapped while the drone flies in it: its surfaces grow in the
view, the red cells are what it keeps off at its height, and it stops before them. **Go to** then sends the drone itself: it
finds the way by that map alone, also through parts nobody has seen yet, looking as it goes. The line at the top left says what
it is at. It works for the simulated drone, the one connected and a flight log played.

**Room Survey** must run on this computer: it makes the map. The flight program must know Navigation (LiftLab's flight program does).

Three computers share the work:

| | does | code |
|---|---|---|
| The drone (Pi) | sends small grey pictures (160 × 120, 4 a second) with its attitude, place and range; flies by the light map: the limits on its speed and the way to the goal, on every step | `runner/pi/cam_live.h`, `space_in.h`, `runner/nav/near_core.c`, the flight program's `nav` |
| Room Survey | finds each picture's place by landmarks, lays its depth into surfaces, cuts the light map around the drone | `survey/live_flight.py`, `live_track.py`, `live_map.py` |
| LiftLab | passes both on, draws the surfaces and where the drone is | `js/live-map.js`, `js/near.js` |

**The light map**: 15 cm cells, 7.2 m across around the drone, in layers. Each cell is free, solid, likely free (nobody looked at it, what is under it is
free) or unseen. A layer is a line of text of at most 500 bytes, sent when it changed and again every 2 s, so a lost one is no harm:

| command | what |
|---|---|
| `space map CELL K OX OY DATA` | layer K, its first cell, its cells |
| `space body R H IX IY IZ IH LOOK` | how much room the drone needs, which of its program's values say where it is, whether its camera looks ahead |
| `space goal X Y`, `space goal none` | where to go |
| `space off` | no more of it |

**The drone's own reckoning drifts** (in the simulator up to a metre and 20° in a minute), and is never put right in flight: a jump would
move everything it keeps off. The map and the goal come in the drone's own frame each time instead. In the view a real drone, or a
log's, is shown where the map has it. While the map has lost its place, the drone goes on as its own page reckons it.

**How it flies** (`nav`, tag Navigation in the program's tuning):

- Towards a thing it goes no faster than lets it stop `navMargin` before it: `navDelay` until it answers, `navBrake` to brake. Along a wall it glides. Nearer than it may be, it backs off.
- Where nobody has looked it goes at `navUnseen` at most by the sticks. To a goal it flies to the edge of what has been seen, waits until more is (`navWait`), and goes on.
- A camera that looks ahead sees where the nose points: the nose turns to the way, and where there is none it looks once all round.
- The base silent for `navKeep` (3 s): it keeps to the last map, at `navBlind`.

The numbers of the page's part are `liveMap` in `defaults/settings.json`: the pictures' `width` and `hz`, `clear` around the drone, `tall`, how wide the
simulated camera sees (`across`), how often the surfaces and the goal go out.

**What it can't do**

- The Pi's camera looks down. It sees a thing as high as the drone only from close by, so it maps floors and furniture, not the wall ahead. A camera tilted
  forward does that. The simulated drone uses a camera of its design that looks ahead when it has one.
- It needs something to see: a plain wall or a dark room has no landmarks. Then it goes by its own reckoning until it knows a place again.
- 20 cm over a carpet, swinging, it doesn't find its place (the flight of 17 December).
- What moves is where it was last seen.
- Thin things (a cable, a lamp's foot, a chair's leg) are often missing. A 4 cm rod in front of a wall that looks the same is seen on some flights and not on others:
  keep an eye on it, and a hand on the sticks.

**How good it is** (24 December 2026), all of it in the simulator or from recordings. No real flight yet.

- Room Survey's walk of 27 November with the drone's camera, its reckoning made up with a drift, six times: the path 14 cm off; the surfaces 6 cm off in the
  middle, 72% of them within 10 cm of the finished ones; 89% of the room found.
- The Salon with a simulated camera looking ahead, eight flights of a minute to spots picked by chance: no crash, the nearest thing 21 to 39 cm from the drone's middle.
  Within a metre of the drone the light map missed 2% of what is solid, and 7% of what it called solid is not.
- In the three rounds before the last changes, 20 such flights, four crashed, three of them into that rod. Eight without a crash don't mean it can't happen.

`survey/test_live_map.py`, `survey/test_live_flight.py`, `runner/nav/test_near.c` and `node tools/test_nav.js` check it.

## Plan a room route

Select a drone and open **Navigation → Route planner** in the left sidebar. Choose **Use this map** for collision geometry around the simulated
drone, or **Open map.dmp** for Room Survey's
**Walk clearance → Navigation map** output. A surveyed room has collision geometry when its **Surfaces** were built
before its map was created; a map of points only has none, and routes go straight through it.

The map is mapped 6 m around the drone and 4 m up (`routeMap` in `defaults/settings.json`). Shut in a room, the whole
room is mapped, and nothing else.

Pick a height and click a light cell for A. Pick B on the same or another level. The preview projects the route
onto the slice, with dashed segments on other levels and rings for vertical moves. Save route JSON exports
turns in metres in the source map's XYZ frame, Z up. Refresh the snapshot by selecting its source again after
changing the room, drone, margin or camera observations.

The browser runs 3D A* on all 26 neighbours, then pulls the way tight. It requires known free cells throughout
a ball around the hub: the drone's reach (its farthest prop tip) plus a margin. Every cell a surface touches counts as
taken. Clearance is only as reliable as the source cells, which may miss thin things or merge unknown space. Map routes reserve another 22 cm for tracking error during planning. The stop check uses
the full prop radius estimate plus the configured margin. This fixed allowance is experimental. There is no
dynamic replanning.

## Follow a simulated route

Snapshots, height selection and routes stay with
the drone while switching in this session. Reloading the page clears them. Room Survey capture and adding
geometry to the shared scene are available from Map editor → Map → New….

With the drone hovering at its height (not still climbing), choose **Use this map**, then **Start at drone**, pick B and press
**Follow in simulator**. The orange ring tracks the drone. **Stop route** cancels following. Switching drones,
resetting, losing required position hold or leaving clear cells also stops the route. Stopping does not guarantee
that the drone can hold its position. Keep watching the flight.

The follower moves the program's own sticks while the program holds its position, climbs and descents included, so it
needs a program with position hold and sticks, as LiftLab's flight program has. Any flight key takes over.
A standalone survey file has no known transform to the map and remains available for preview and export only.
No route commands are sent to hardware.

A person or future vision model can supply a goal in map coordinates. The planner checks the grid independently.
Physical flight still needs reliable map alignment, live localization and handling of stale observations.
