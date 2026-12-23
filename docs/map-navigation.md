# Map navigation

## Plan a room route

Select a drone and open **Navigation → Route planner** in the left sidebar. Choose **Use this map** for collision geometry around the simulated
drone, or **Open map.dmp** for Room Survey's
**Walk clearance → Navigation map** output. A surveyed room has collision geometry when its **Surfaces** were built
before its map was created; a map of points only has none, and routes go straight through it.

The map is mapped 6 m around the drone and 4 m up (`routeMap` in `defaults/settings.json`). Shut in a room, only the
room is mapped, in finer cells.

Pick a height and click a light cell for A. Pick B on the same or another level. The preview projects the route
onto the slice, with dashed segments on other levels and rings for vertical moves. Save route JSON exports
turns in metres in the source map's XYZ frame, Z up. Refresh the snapshot by selecting its source again after
changing the room, drone, margin or camera observations.

The browser runs 3D A* on six face neighbours, minimizing grid distance. It requires known free cells throughout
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
