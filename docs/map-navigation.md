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

**The ground map**, a card in the Navigation tab, is the same room from above: the floor in the colours the cameras saw, darker where
something stands on it (over 12 cm), the path flown, the goal and the way to it, and in red what the drone keeps off. A click sends the drone there. The wheel or a pinch zooms, dragging moves it,
and ⌖ shows all of it again, along with the drone.
Drag it by its name onto the 3D view to have it there, or use Settings → Ground map.

### The cameras

Any number of them, looking any way: from none (no map) to one down and several around. Together they give one place for the drone, so one that sees a plain wall
is carried along by the others. Each is a part of the design marked as a camera, with where it sits and how wide it sees; **Computers → the camera → Pictures from** says how its
pictures come:

| Pictures from | |
|---|---|
| The drone's Pi | a camera of its programs: `dfb_flow --camera N`, with the number set here ([pi-suite.md](pi-suite.md)) |
| A video stream | a video board or a network camera with a link of its own: its address, `http://`, `https://` or `rtsp://`. MJPEG, single JPEGs, or anything FFmpeg reads. Room Survey reads it, and the settings show what it sees |
| The simulator | drawn here from where the connected drone is: a camera it doesn't have, looking at the map open here |

They can be mixed. The flow sensor's camera needs no setting, and the simulated drone's all come from the simulator.

**What the simulator draws for them** is the map as it is: not the grid nor the outlines, nothing see-through because it stands in your way, and the same by day, at night and in the rain.
The city and the ground have no pattern of their own, so every surface gets a grain, from sand to stains: how much of it is the map's Floor texture, how it looks is `simCamera` in
`defaults/settings.json`. At Floor texture 0 there is nothing to find a place by.

- **A stream is late**, and nobody says by how much. Room Survey lays the turns seen in the video over those the drone felt and finds out, once it has turned a little.
  Until then only pictures from when the drone hung still count.
- **A camera never sits quite as the design says.** The one that looks down holds the others: their turn is put right while flying, up to about 5°. Three degrees or more, or a
  lens much wider or narrower than set, is said in the camera's settings.
- **The rangefinder sits where the design says.** The map has its size from it, so it matters: one 3 cm under the drone's middle that counts as in it
  makes a map flown at 80 cm 4% too small, and lets it lean.
- **What each is good for.** The one down keeps the drone's place best and sees the floor. What sticks out or hangs at the drone's own height (a shelf, a lamp, an open cupboard)
  only a camera that looks level can see. On its way to a goal the drone turns until the nearest of its cameras looks where it flies.

Three computers share the work ([who does what](who-does-what.md), and what each does when another isn't heard):

| | does | code |
|---|---|---|
| The drone (Pi) | sends its cameras' pictures, small, grey and compressed (160 × 120, 4 a second, 3.8 KB each instead of 19; the map made from them is as good), with its attitude, place and range; flies by the light map: the limits on its speed and the way to the goal, on every step | `runner/pi/cam_live.h`, `space_in.h`, `runner/nav/near_core.c`, the flight program's `nav` |
| Room Survey | hears the drone and reads the streams, finds the place of each moment's pictures by landmarks, lays their depth into surfaces, cuts the light map around the drone and tells it that and its goal, draws the ground map | `survey/live_drone.py`, `live_flight.py`, `live_cameras.py`, `live_track.py`, `live_map.py`, `live_ground.py` |
| LiftLab | says what the design is, gives the goal, draws the surfaces, the ground map and where the drone is. The simulated drone and a log are in the page: it passes on what they say, in a real one's words | `js/live-map.js`, `js/camera-source.js`, `js/ground-map.js`, `js/near.js` |

**The page may go.** The connected drone's map is made and told without it, over a line of its own from the bridge. Close the tab in flight: the drone stays where it is, and its map goes on. Open LiftLab
again and connect: Navigation is on, with the same map. A minute after nobody is there and the drone is down, or not heard, it ends by itself. The next flight always begins a new map, with no goal.

**What is known.** Every kept picture votes on each 8 cm cell it sees, a near look for more than a far one. Two votes make a cell known. Where at least three looks agree on
a thing, 0.75 do, and where they contradict each other it takes up to four: so what was only passed at 2 or 3 m shows too, and depth that is off doesn't. That a place is free
always takes the two. For the drone's own light map enough votes do, whether they agree or not, and things are 3 cm thicker in it: a surface right at the edge of a cell would
leave that free, and it may be a little off. (At 1 cm it judged some distances worse than before; at 5 cm it takes long ways round gaps it fits through.)

**The map stands upright** by what all kept pictures together have for up; one alone is good to a degree or two. A drone's idea of level is off the same way all the time, though, by
0.8° in the simulator, and 6 m on that is 8 cm. So over a few metres the drone's own height counts more, which comes from the rangefinder (not where it says that the map leans by 3° more:
that is a slope). When the map leans by more than 0.4° all of it is set right at once.

**How it begins.** Once the drone is 30 cm up, or after 3 s if it flies as low as that: from a hand above the floor little is in sight, and maps begun there lay up to a metre aside at first. The map's
frame is the drone's own as it was at the start: as long as it hasn't gone 25 cm nor turned by 10°, its own word is better than the first pictures, so all of the map is held to it, in height to the end. A beginning
that has the drone where it can't have got to is thrown away, and the map begins again. That one is a new map to everybody: the drone forgets what it had of the first, and any goal.

**The light map**: 15 cm cells, 7.2 m across around the drone, in layers. Each cell is free, solid, likely free (nobody looked at it, what is under it is
free) or unseen. A layer is a line of text of at most 500 bytes, sent when it changed and again every 2 s, so a lost one is no harm:

| command | what |
|---|---|
| `space map CELL K OX OY DATA` | layer K, its first cell, its cells |
| `space body R H IX IY IZ IH LOOK` | how much room the drone needs, which of its program's values say where it is, which way its cameras look: a bit for each of 16 directions round the nose, 1 ahead |
| `space goal X Y`, `space goal none` | where to go: said again 2 or 3 times a second, and forgotten 3 s after the last time |
| `space off` | no more of it |

**The drone's own reckoning drifts** (in the simulator up to a metre and 20° in a minute), and is never put right in flight: a jump would
move everything it keeps off. The map and the goal come in the drone's own frame each time instead. In the view a real drone, or a
log's, is shown where the map has it. While the map has lost its place, the drone goes on as its own page reckons it.

**How it flies** (`nav`, tag Navigation in the program's tuning):

- Towards a thing it goes no faster than lets it stop `navMargin` before it: `navDelay` until it answers, `navBrake` to brake. Along a wall it glides. Nearer than it may be, it backs off.
- Where nobody has looked it goes at `navUnseen` at most by the sticks. To a goal it flies to the edge of what has been seen, waits until more is (`navWait`), and goes on.
- With cameras that look level it turns until the nearest of them sees the way, and where there is none it looks once all round.
- The base silent for `navKeep` (3 s): it gives up its goal and stays where it is. By the sticks it flies at `navBlind` at most, by the last map. The base back, it goes nowhere until it is sent again.

The numbers of the page's part are `liveMap` and `groundMap` in `defaults/settings.json`: the pictures' `width`, `hz` and `quality` (JPEG's; 0: as they are), `least`, how few and how small they may get where the link hasn't room for more (first fewer, then smaller; measured on recorded rooms, 112 wide gives as good a depth as 160, 80 wide a worse one, and it finds its place within 3 cm with all of them, two a second or five), `clear` around the drone, `tall` over and under it, how wide the
simulated camera sees (`across`), how often the surfaces are asked for (`look`), the drone's size is said (`say`; the goal five times as often), a drone in the page is passed on (`tell`) and the connected one asked about (`ask`).
Of the ground map: `closest`, how many metres across it shows zoomed all the way in; `step`, a zoom button's; `wheel`, the wheel's.

**What it can't do**

- With only a camera that looks down it can't see what is beside it. From 85 cm up that camera sees 30 cm to each side at the height of a table, and the floor under the table's edge.
  Sent through a furnished room like that, 8 of 11 simulated flights crashed. So then **Go to** takes the drone only where it has flown: fly it out by the sticks, and it finds its way back.
  By the sticks it is up to you what is ahead.
- It needs something to see: a plain wall or a dark room has no landmarks. Then it goes by its own reckoning until it knows a place again.
- 20 cm over a carpet, swinging, it doesn't find its place (the flight of 17 December).
- What moves is where it was last seen.
- Thin things (a cable, a lamp's foot, a chair's leg) are often missing. A 4 cm rod in front of a wall that looks the same is seen on some flights and not on others:
  keep an eye on it, and a hand on the sticks.

**How good it is** (24 and 25 December 2026), all of it in the simulator or from recordings. No real flight yet.

- Room Survey's walk of 27 November with the drone's camera, its reckoning made up with a drift: the path 6 to 7 cm off; the surfaces 5 cm off in the middle, 79% of
  them within 10 cm of the finished ones.
- A made-up room, by its cameras, all but the one down mounted 5° wrong: down and ahead, the path 1 to 2 cm off; five cameras the same, also with two of them seeing nothing.
  Without one that looks down it is worse: ahead and left 8 cm, ahead alone 19 cm.
- A video stream 0.42 s late: found to 0.04 s. In the Salon, the camera ahead 0.6 s late: found to 0.01 s, and the surfaces 5 cm off in the middle.
- The Salon in the simulator, about 45 s in the air each, to spots picked by chance: nine flights with a camera that looks ahead (four of them with left, right and back ones as well), no
  crash, the nearest thing 21 to 42 cm from the drone's middle. Before the last changes some such flights did crash, most of them into a 4 cm rod: nine without a crash
  don't mean it can't happen. Four more since the map has its right size (24 December 2026), no crash: they went to spots picked by chance, the nearest
  thing 24 to 35 cm away, 10 of 19 spots reached in the time.
- A tight corner of the Salon, flown on purpose, is **not solved**: three flights came as near as 12 cm to a thing there and reached none of their spots. The version before came
  as near as 8 cm and reached one.
- Parkour city in the simulator, cameras down and ahead: through the tunnel (1.6 m wide, 1.4 m high), back along it and through two gates in one flight of 80 s, the nearest thing 50 cm from the
  drone's middle, its place 16 cm off in the middle. Things more than 4 m away aren't mapped until it comes nearer.
- The Courtyard in the simulator, cameras down and ahead: up, once round, through the arch, round the fountain, through the pergola from end to end and home, three flights of 94 to
  110 s, every goal reached to 20 cm, the nearest thing 33 to 39 cm from the drone's middle; one of them went round the pergola instead. Drawn over the real yard the ground is 3 to 4 cm
  off in the middle, things 3 to 5 cm (90% within 11 cm). Of a narrow thing it flies past, such as the arch's leg, it has between a tenth and most of the near side. The path itself, turned and moved to fit best, is 1 cm off; the same in two recordings there, 1 cm in the Salon, 4 to 7 cm in Parkour city.
- The same tour since Room Survey makes the map without the page, five flights: all 25 spots reached to 20 cm, the nearest thing 31 to 40 cm away. Where the drone was at a picture is known 0.12 s later in the
  middle (95% within 0.2 s); how far the things in it are, about 0.2 s after that. The simulated drone now says how it leans as its own program has it, like a real one, 0.8° off; the flights before had it perfect. In the last flight, with the map held to
  the drone's own frame at the start, the drone's place was 1 cm off in the middle (95% within 4 cm) and the map's height 5 cm at most after the first 3 s.
- The connected drone, played by a second LiftLab behind the real bridge: with the tab closed on the way it was told to stay after 0.04 s and stayed, its map went on, and the page opened again found it. The bridge
  killed on the way, it hovered, and went on only when it was sent again. Taken over by a key on the way, the goal was gone after 0.04 s. It came to its spots to 10 cm.
- **It needs a computer with time to spare**: the depth of a picture takes 0.2 s. With two such flights at once on one computer the map got a third of its pictures, and the drone
  dithered in gaps it otherwise flies through.
- With only the camera that looks down, flown out 1.5 m by the sticks: back by itself to 11 cm. Sent where it had not flown, it stays and says so.

`survey/test_live_map.py`, `survey/test_live_cameras.py`, `survey/test_live_flight.py`, `survey/test_live_drone.py`, `runner/nav/test_near.c` and `node tools/test_nav.js` check it.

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
