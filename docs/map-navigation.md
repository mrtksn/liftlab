# Map navigation

## Plan a room route

Select a drone and open **Navigation → Route planner** in the left sidebar. Choose **Use World** for collision geometry around the simulated
drone, **Use camera grid** for a snapshot of the running camera mapper, or **Open map.dmp** for Room Survey's
**Walk clearance → Navigation map** output. A visual point cloud alone does not establish clearance. Prefer the
survey grid when the imported World object lacks collision geometry.

Pick a height and click a light cell for A. Pick B on the same or another level. The preview projects the route
onto the slice, with dashed segments on other levels and rings for vertical moves. Save route JSON exports
turns in metres in the source map's XYZ frame, Z up. Refresh the snapshot by selecting its source again after
changing the room, drone, margin or camera observations.

The browser runs 3D A* on six face neighbours, minimizing grid distance. It requires known free cells throughout
a cube around the hub using the simulator's prop radius estimate plus the mapper margin. This can reject tight
diagonal passages. Clearance is only as reliable as the source cells, which may miss thin surfaces or merge
unknown space. World and camera routes reserve another 22 cm for tracking error during planning. The stop check uses
the full prop radius estimate plus the configured margin. This fixed allowance is experimental. There is no
dynamic replanning.

## Follow a simulated route

Each drone has its own mapper settings, saved with the fleet. Snapshots, height selection and routes stay with
the drone while switching in this session. Reloading the page clears them. Room Survey capture and adding
geometry to the shared scene are available from World → New.

With the drone hovering, choose **Use World** or **Use camera grid**, then **Start at drone**, pick B and press
**Follow in simulator**. The orange ring tracks the drone. **Stop route** cancels following. Switching drones,
resetting, losing required position hold or leaving clear cells also stops the route. Stopping does not guarantee
that the drone can hold its position. Keep watching the flight.

The follower uses simulator position and velocity. The original navigation controller receives local position
targets. The programmable Pi position-hold example receives brief forward and sideways commands while holding.
It supports level routes and the pilot maintains altitude. Generic starter programs lack these commands.
A standalone survey file has no known transform to the World and remains available for preview and export only.
No route commands are sent to hardware.

A person or future vision model can supply a goal in map coordinates. The planner checks the grid independently.
Physical flight still needs reliable map alignment, live localization and handling of stale observations.

## Earlier navigation stack

The simulator's original navigation and the historical Pi implementation are described below. The current
programmable Pi companion rejects the old map commands. Room Survey's send and live fix nodes therefore need
a new receiver before they can guide that runtime.

The drone flies on what it measures itself (the flight core's attitude, the downward camera's flow, the rangefinder,
the barometer) and on what a **mapper** tells it: a **map** of the space around it and **position fixes** in that
map. The mapper is whatever can afford the heavy work: a computer on the ground running Room Survey, or the
simulator. The drone only ever gets two small things from it, in one format, by any route.

Nothing on the drone depends on the mapper being there. Without a map it flies as before. Without fixes its position
drifts as before (flow only). A map that stops changing stays the last one it had.

## On the drone: what it is given

Both arrive as text commands (the radio's text, the Pi's command port, or the simulator's link), so the same lines
work over every link:

- **The map** (`map_core.h`): a grid of the space in the map's own axes. Each cell is *unknown*, *free* or
  *occupied*. It comes as a file (`file NAME SIZE CRC` / `fd` / `file end`, `file_rx.h`) named `map.dmp`; the
  navigation takes it when it is whole (`dfb_pi` also loads `map.dmp` from its folder when it starts). Format: magic
  `DFMP`, version, resolution [m], origin [m] (the corner of cell 0,0,0), size in cells nx ny nz, then runs of cells
  (a kind and a length: unknown, free or occupied cells, or cells as the row or the layer before, since walls and
  floors repeat), then a CRC-32. A room or the parkour city at 11 cm is a few hundred bytes; the file link takes 32 KB.
- **A fix**: `mapfix T X Y Z PSI [SIGMA]`: where the drone's hub was at time T [s], in the map's axes [m]. T is on
  the drone computer's clock (`dfb_pi`: CLOCK_MONOTONIC, the clock its camera's pictures and range readings carry;
  the simulator: the board's), or, at zero or below, that many seconds ago. PSI [rad] is the turn from the map's axes to the navigation's (the flight core's
  heading has no north: it starts where the drone points and drifts, and the mapper sees both). SIGMA [m], how sure.
  The first fix anchors the map to the navigation's estimate (nothing jumps); after it each fix corrects the
  estimate, as a GPS fix does (the estimator's fix without a velocity, or with the GPS's velocity when there is a GPS),
  so the flow's drift goes. `map fuse off`: fixes only place the drone in the map.
- `mapanchor X Y Z HEADING`: placed by hand: the hub is at X Y Z in the map, its nose HEADING degrees from the map's
  +X toward +Y. An anchor doesn't go stale (the flow carries the position on); fixes, when they come, correct it.
- `mapguard RADIUS [V_UNKNOWN]`: the drone's radius with its margin (the occupied cells are grown by it) and its speed
  near the unknown; `map`: how the map and the fixes stand; `map clear`.

The navigation keeps the map in the map's axes and turns points by PSI to look them up, so a new PSI needs no new
map.

## On the drone: what it does with them

- **The guard** (in `nav_step`, for every pilot: sticks, text commands, return home, the fleet program): the target is
  cut short so the drone stops before an occupied (grown) cell, and goes at most half a metre into unknown space;
  toward what's mapped it flies no faster than it can stop in the room left (1 m/s² of braking), and near the unknown
  slowly. The margin grows by 15 % of the distance flown since the last fix or anchor (up to 1 m): without fixes, the
  flow's error grows with distance. Too close already, the target goes back so it backs off. While the sticks move the target, it waits where the guard stopped it (rather than running on into what's in the way); a go-to keeps its place and goes on as the map opens. Not while it lands
  (the floor is in the map too), and not without a fix for 10 s (where it is in the map is no longer known). Within
  its radius of something (an overshoot, a map that moved): along it or away, slowly; toward it, the target goes back to
  the margin's edge.
- Later: **routes** for go-to and return home around what the map shows (a search on the grid).

## Mappers

- **The simulator** (Navigation → Simulated mapper), from one of two sources:
  - *the World as it is*: the World's boxes (the city, imported objects, a survey brought in as a model) around where
    the drone starts, every cell free or occupied at once;
  - *what the drone's cameras see*: the map starts unknown; a few times a second each camera on the frame (camera parts
    along their view, the downward flow camera) casts rays across its field of view, marking cells free up to what
    each ray meets within the camera's reach and that cell occupied, as a reconstruction from the pictures would; where
    the drone has been is free. The map goes up again as it grows (every 2 s by default).
  Fixes from where the drone truly is, with the noise, rate, delay and dropouts set. It reaches the drone by its own
  link (straight to the navigation's board, at once, as Room Survey reaches the Pi's command port over the Wi-Fi; lost
  while the drone's radio link is down), or by the radio's text commands (a few lines a second, shared with the fixes:
  a map takes a while).
- **Room Survey** (survey/README.md, *A map for the drone*): a walk's clearance grid as the map file (node
  *Navigation map*), sent to the Pi's command port over the Wi-Fi with the guard's radius and an anchor (node *Send to
  the drone*). Live fixes (*Fixes to the drone*): each picture from the drone's own downward camera located in a walk
  recorded through that camera, with the flight core's heading at that moment, sent as `mapfix` (`drone_fixes.py`).

Which cameras a mapper uses, and where they are, is the design's: any camera part on the frame, any computer that
reads it. The drone's side doesn't know or care.

## Status

| Piece | State |
| --- | --- |
| Map format, load, look-ups (`map_core.c`, `test_map.c`) | built |
| The guard in the navigation | built |
| Fixes anchor the map and correct the position estimate | built |
| `dfb_pi`: `map.dmp` and the map commands | built |
| Simulator: map from the World, sent up the radio or to the board, fixes with noise, delay and dropouts (Navigation → Simulated mapper) | built |
| Simulator: map from what the cameras see (unknown until seen) | built |
| Room Survey: map file, sent with an anchor | built |
| Room Survey: live fixes from the camera's frames | built (checked on a walk's own frames: the heading turn steady within ±2.5° over 560° of turns) |
| `mapanchor` (placed by hand), the margin growing with distance since a fix | built |
| Routes around obstacles | Browser planning, export and simulator following implemented. |

Checked in the simulator (open World; fixes 5 a second, 3 cm noise, 0.2 s delay):
- A wall 3 m ahead, told to go 6 m: the toy drone on its flow camera comes to 2.65 m and settles at 2.51 m (its
  radius 0.39 m and the margin; without the map it flies into the wall); a GPS quad comes to 2.84 m.
- A minute's hover: the toy drone's estimate within 0.08 m of where it is (0.17 m without fixes), held within 0.24 m.
  A GPS quad's hold in the simulator is poor with or without the map (it circles, a few metres over the minute; the
  nav test's GPS hold fails the same way): the fixes, at the estimator's gains (0.8/s on position), only take some of
  it out.
- The map from the cameras, the same wall, told to go 6 m: the toy drone (a front camera, the flow camera) climbs and
  goes out as the map opens, stops at 2.72 m and settles at 2.61 m. A drone with no camera sees nothing: it only creeps
  into the unknown.
- The link cut while hovering: the fixes stop reaching it, it flies home and lands (the guard stands down after 10 s
  without a fix).

## Downward camera floor map

Select a drone and open **Navigation → Camera localization → Floor map**. Start the local Room Survey server
(`survey/Room Survey.command`). Restart it if it was running before this feature was installed.

1. For live pictures, open **Room Survey**, select the drone's downward camera in Device and recording,
   connect it, then close the dialog. The Pi flow program must already stream frames and the Pi companion
   must supply ToF readings. The server has one camera source shared across tabs.
2. For replay, choose **Refresh sources** and select a recorded downward walk instead.
3. Choose a new map or a saved set of landmarks. Start mapping with the camera steady above a textured,
   approximately flat floor. The first five usable ranges must agree within 16%. Move slowly with overlapping views.
4. Pause to inspect the track. **Save map** writes a new folder under the survey output's `floor-maps/`.
   It contains a transparent PNG, an annotated preview, the latest session's accepted XY track and reusable landmark descriptors.
   Select that map on a later run and show the camera an area it recognizes. Switching drones pauses capture.
   Unsaved maps live in the local server, which keeps up to six sessions.

The Mac pairs range and attitude with the camera timestamp. The current programmable Pi companion no longer
sends the old attitude feed. With **Assume a level camera** enabled, missing attitude uses a vertical projection
and image matches supply relative rotation. Disable it to require measured attitude. The display identifies
the assumption and whether a matching lens calibration was available. Without calibration the focal length
is estimated at 200 pixels for a 320-pixel image. Check scale against a known distance.

The mapper projects onto one horizontal surface, matches SIFT features and falls back to short optical-flow
tracks between pictures. It estimates planar translation and rotation and rejects inconsistent scale, weak
matches and competing locations. Matching a stored view anchors the current position again. The adjustment
is the difference from the sequential estimate when both are available. Earlier pixels and poses are not
globally optimized. After tracking loss the dot stays at the last match. The line joins accepted samples and
may span gaps. Return to mapped texture to recover.

The map spans 16 × 16 m at 1 cm per pixel, centered on the initial camera position. Resolution does not imply
centimetre accuracy. Furniture, repeated patterns, tilt, rapid motion and missing range can distort the map
or interrupt tracking. This is a photographic layer. It supplies neither obstacle clearance nor control
commands. Corrections affect only the displayed and saved camera track.

## Install visual navigation

In **Navigation → Camera localization**, choose the computer for the selected drone.
**Refresh sources** checks the service. **Simulator** contains the route planner and synthetic mapper.
The Computers duty still assigns the original onboard control loop. Neither visual service runs that loop,
executes routes on hardware or sends corrections to the flight controller. Processing advances while the
browser requests pictures. Keep the page open. Only one service should consume the Pi camera and range port.

### Ground station on macOS

From the updated checkout run `open "survey/Room Survey.command"`. Restart an older server first.
Connect the downward camera in Room Survey, or replay a walk. Choose Ground station and refresh sources.
This is the preferred host for a Pi Zero because image matching competes with the onboard programs.

### Raspberry Pi OS

Disconnect the Room Survey camera and leave the existing flow and range programs running.
The flow program must provide DFF1 pictures on local TCP 14682 and the companion must send range
to local UDP 14683. From the Mac checkout substitute your SSH destination in both commands.

```sh
sh survey/install-navigation.sh pi@raspberrypi.local
ssh -L 8780:127.0.0.1:8780 pi@raspberrypi.local
```

In the Pi shell install the dependencies and start the service.

```sh
sudo apt install python3-opencv python3-numpy
cd ~/liftlab-navigation
python3 -c 'import cv2; cv2.SIFT_create()'
nice -n 10 python3 pi_navigation.py --turn 90
```

Use the actual camera mount angle in degrees. Optionally copy the matching Room Survey camera calibration
to `~/liftlab-navigation/calibration.json` and sensor settings to `~/liftlab-navigation/sensors.json`.
Keep SSH open. Choose Pi, refresh sources and start mapping. The Pi uses live frames and assumes the
camera is level. Saved maps stay under `~/liftlab-navigation/floor-maps`. Copy a complete saved map
directory between the two hosts' floor-maps folders to reuse landmarks. Ctrl-C stops the service.
Check CPU, memory and camera frame timing on the bench. Pi Zero throughput has not been measured.
