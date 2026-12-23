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
