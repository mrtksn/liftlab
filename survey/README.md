# Handheld room survey

Walk a room with the camera and it becomes a 3D map, and from that a LiftLab map to fly in.

Open **Room Survey.command** on the Mac: it starts the survey server, which drives the camera and does the processing. The page is the same in LiftLab (**Map editor → Map → New… → Room Survey…**) and on its own at http://127.0.0.1:8779.

| Screen | For |
| --- | --- |
| **Rooms** | Every recording, by its photo and next step. ⋯ renames it, downloads it (all its files, with the original photos) or moves it to the trash (with Undo) |
| **Record** | The camera's picture, the map growing, and one button |
| **Room** | The room in 3D, its timeline, and a panel: the next step, the results, using it, fixing it |
| **Pipeline** | *How it's made* on a result: the graph behind it, editable |
| **Setup** | The camera, its lens, the sensors, the mount, the live map and the server's address |

Esc, or the bar's ‹, goes back one level.

1. **New survey.** The camera connects by itself, over SSH to the drone's Pi (`pi@raspberrypi.local` unless Setup says otherwise), and keeps trying while it can't. The Pi needs Picamera2 and its hardware MJPEG encoder; a cold start on the original Zero can take a minute. It sends 640 × 480 pictures, eight a second, turned 180° for the inverted mount.
2. **Record.** Motors off, drone in hand. Move sideways in a slow arc, keep overlapping things in view and come back to where you started; don't point only at a blank wall or turn on the spot. The first map comes after 12 views, about six seconds. Green squares are what the picture shares with the walk.
   **Lost** means the picture hasn't matched the walk for 1.5 s (`follow.py`): the map will have a gap there unless you go back to the photo it shows. It misses some gaps and is sometimes slow to see it is back. On four recorded walks it was on for 95, 83, 73 and 7 % of the time that ended up unmapped, and for 3–28 % of the mapped time.
   **Mark a distance** gives the map its true size: mark one end, walk straight to the other, mark it, enter the metres. **Start on a level surface** levels it from the first two seconds, held still (needs the mount angles in Setup).
3. **Finish**, or the camera dropping, saves the walk, and its full map builds whether or not the page is open.
4. **Next step** says what the room still needs, in this order: its map, its surfaces, its size and level when the surfaces didn't find them, its LiftLab map. The rest can be done in any order.

| Result | What it is | Needs |
| --- | --- | --- |
| **Points** | What the camera saw, as coloured points | |
| **Surfaces** | Walls, floor and furniture, to collide with | [a depth model](#surfaces) |
| **Photoreal** | The room as it looks (Gaussian splats) | [Brush](#gaussian-mapping) |
| **Mesh** | One solid surface | Photoreal |
| **Free space** | Where the drone fits | Photoreal, a scale |

Each is a preset file with a `result` entry (`presets/`: label, about, order, and `next` for the one Next step suggests), so another preset can be a result too.

**Size** (Fix) marks two moments on the timeline and the metres between them, for a walk without a marked distance; the map is built again at that size. A map can also get its size from the distance sensor. Without one, its units are relative, and the surfaces measure a size when the walk has range readings. **Level** turns the room by hand; otherwise the floor its surfaces found levels it, or the drone's sensors, and the panel says which (with the sensors' ±).

The timeline is green where the walk is mapped, amber where a gap was filled in between mapped photos, purple where an end was extended from the last speed. **Inspect** has the tools to check a room: Photo and depth, Gaps, Find a photo in the map, What's drawn, Numbers, and one for each kind of result shown.

Walks are saved in LiftLab's `captures/room-surveys/<walk>/` (the repository root's, not inside `survey/`): the photos, `timestamps.csv` with their times on the camera's clock, the sensors' readings, `survey.json` (the map) and `walk.json` (name, level set by hand, whether its LiftLab map was made). The trash is `.trash` beside them. A failed build says why in the room and leaves the last map in place. The reprojection error under Numbers is how well the pixels fit, not how true the map is: that needs a second measured distance.

## The map of a flight

While a drone flies with LiftLab's **Navigation** on, the same server maps the room from its pictures as they come (`live_drone.py`, `live_flight.py`, `live_cameras.py`, `live_track.py`, `live_map.py`, `live_ground.py`): [the live map](../docs/map-navigation.md#the-live-map). It hears the connected drone itself, by the same bridge as LiftLab's page, and tells it the map; the page may be closed meanwhile. It also reads the cameras that stream by themselves. It keeps nothing. Close it in flight, and the drone is told that its map is gone: it hovers, and by the sticks nothing holds it back any more.

## Processing pipeline

**How it's made** on a result opens the graph behind it. It is described entirely as data: nothing in the page names a method.

- **Operators** (`operators.py`) are the processing steps the Mac can run: camera map, depth models, backprojection, landmark and depth surfaces, AI depth planes, Gaussian map, Gaussian mesh, walk clearance and LingBot-Map. Each declares typed inputs and outputs and its parameters, with the control to draw for each (number, whole number, checkbox, choice), its range, default and help. Choice options come from the modules that implement them. `GET /operators` returns the catalogue. `POST /operator` runs one: it returns outputs, reports a background job as pending, or asks the browser for work it does there (depth predictions for AI depth planes). Results built with non-default settings, such as Gaussian training steps, are kept beside the default ones.
- **Nodes** are an operator, its input connections and its settings. A node can override its operator's controls by key (label, default, range, options, help, hidden). Code nodes declare their own ports, output type and controls, and read the values as `settings`. Any operator node can carry code that calls `runNative(settings)` and edits its first output.
- **Presets** are JSON files: built-ins in `presets/`, yours in `presets/user/` (Save preset). A preset can define its own controls (checkbox, choice, number, button). A node setting follows one when it holds `{"var": "key"}`; in the inspector, choose “New preset control” beside any setting to create and bind one. A button control runs the pipeline to the node named in `run`. Choice controls can take their options from an operator parameter with `options_from`.
- **Viewer** nodes choose which outputs the 3D view and the frame panel show. Panels for Gaussian maps, clearance and LingBot results appear when the viewer shows that data type.

**Seeing where data comes from.** Each node shows its **Inputs** and **Outputs** with their data (Data in, Data out), its settings, and its **Source code**: the operator function, the helpers and server methods it calls and the modules they use, read from the server as it runs. **What's drawn** (Inspect) lists every drawn layer with its node, port and type, how much it holds, how it is drawn and its data, and what each route mark and timeline colour means. The viewer draws only connected data: the route is the **Replay path** node's output (one pose per recorded frame, each saying whether it was given, filled between poses, or extended at an end, by the node's settings). The Gaussian mesh and splat fit take every number that shapes their result as settings; a mesh built with other settings goes in its own folder (`mesh-v1-<hash>`).

Opening a preset collects outputs that already exist and stops at the first node that would start new work. Run to node builds the selected node and everything it needs.

Data types (`TYPES` in `operators.py`) declare how they are displayed (map, points, polygons, splats, frames, table, …) and which tool panel goes with them, so a new operator that produces an existing kind of data needs no dashboard change. Thresholds the processing used to fix — ToF scale checks, up-axis limits, frame recovery and gap repair, cloud-plane support, clearance grid and pose gaps — are operator settings with the previous values as defaults.

**The drone's own camera.** In Setup → Camera, *The drone's downward camera* records through the drone's
flow program instead of Picamera2 (`pi_drone_camera.py` over SSH; `dfb_flow --frames`, docs/pi-suite.md): every tenth
frame, 320 × 240, balanced on the drone, three a second, with its flight telemetry and ToF readings, while the
drone's programs run. Give it a lens calibration file of its own (its pictures are smaller and unprocessed).

**Setup** holds how this Mac drives the hardware, saved as `device.json` in the survey folder: the Pi's SSH destination, image size, frame rate, JPEG bitrate, 180° rotation, the lens calibration file and checkerboard size (the printable target follows it), ToF I²C address and poll rate, telemetry UDP port, and the live map's view spacing and limits. `--pi` on the command line still overrides the destination. Camera and sensor changes apply the next time it connects.

**Lens.** Without a calibration, COLMAP estimates a shared fisheye model from the walk. To measure it, open the checkerboard in Setup → Lens on a flat display or paper, add at least 12 sharp views of it at different tilts and distances, out to the edges, then fit. The fit is for this lens, crop, orientation and resolution.

## Live photographic floor map

LiftLab's **Navigation → Camera localization → Floor map** uses this server for live stitching, recorded walk replay
and matching against saved landmarks. The programmable Pi companion supplies range but no legacy attitude stream. The optional level-camera mode
works without that stream. The photographic map is separate from the 3D clearance grid below.

## A map for the drone

A pipeline node (group **Drone**) turns a walk's free and occupied space into a map for navigation
([docs/map-navigation.md](../docs/map-navigation.md)):

- **Navigation map** (from **Walk clearance**): the clearance grid merged into the drone's cells (8 cm by default,
  coarser if the map wouldn't fit the drone: 450 000 cells, 32 KB). A merged cell is occupied if any of its cells is,
  free if at least half are, unknown otherwise; *Space the walk didn't see through* can call the unknown free when the
  walk saw the room's surfaces (the clearance grid only calls a cell free where two views saw through it). It writes
  `map.dmp` (`nav_map.py`, the format of `runner/fc/map_core.h`) beside the clearance grid, with a download link, and
  warns when the walk's map isn't levelled from the IMU.

Nothing on the drone reads the map yet: the wall guard and map position went with LiftLab's own flight control, and
the flight program doesn't have them. Until it does, the page doesn't offer the two parts that sent to it. Their code
is kept: the hidden **Send to the drone** node (`operators.py`), which sends the map to the Pi's command port with the
guard's radius and where the drone is, and **Fixes to the drone** (`drone_fixes.py`, action `drone-fixes`), which
locates each live picture in the open walk's map and sends the drone where it is.

For a walk recorded through the drone's camera held level at flight height the ToF hardly changes, so lower *Smallest
spread of ToF distances* (0.1 m) in its Pipeline for the walk to get its scale; and with its 320 × 240 pictures, *Use
every Nth frame* 1 and *Focal length guess* about 200 px.

## Surfaces

**Surfaces** (`room_surfaces.py`) are the room to fly in: one closed shell of the floor, the walls and the furniture, from the depth of every photo.

1. Each photo's depth is laid onto the landmarks it sees, with a smooth correction over the picture. On landmarks kept out of the fit it was 2.0–2.2 % off on three recorded walks (4–5.6 % before the correction).
2. The floor is found, and levels the map.
3. The photos vote on 5 cm cells. A cell is free where photos looked through it and it hangs together with the walk. **Space nobody looked at** closes the room, so a route never goes there, but nothing is there to hit; only what lies over open space is open, up to **Room height**, since a camera held level sees little above it.
4. The shell is drawn in the photos' colours, faint where nobody looked.

It needs no size and no level. With range readings it measures the size, and Size says **From the range sensor**; the import note says how well that held on readings kept out of it. It also picks where flights start: flat floor with the most room around and over it.

**Depth from** picks the model: whichever the walk already has every photo of, else Depth Anything V2 Small. That one runs on this Mac with onnxruntime, which `requirements.txt` installs, and fetches its model once (27 MB, from Hugging Face, checked against a known hash). The first build of a walk works through every photo, about 7 a second. Until it is there, Next step says so.

What to expect: thin things (cables, chair legs), glass and mirrors can be missing, and edges are a few centimetres off. Leave the drone a margin.

## Frame depth replay

**Inspect → Photo and depth** switches the photo on the timeline between the recorded one and four depth sources. The original photo includes the full fisheye field of view. All four depth previews use the central rectified camera view.

| Frame source | What the colours show |
| --- | --- |
| Depth Anything V2 Small | Relative inverse depth from each image. Yellow is near, purple is far. |
| Apple Depth Pro 2 Small | Video depth using overlapping eight-frame windows and the rectified focal length. Estimated metres use a fixed 0–8 m colour scale. |
| LingBot-Map | Relative depth for each image in a 48-frame group with up to four preceding context frames. Scale can vary between groups. |
| Gaussian rendered depth | Visible surface depth rendered from the saved splats. The selected frame indicates a saved, interpolated or nearest camera pose. Black pixels have no usable surface depth. |

With the recorded photo selected, **Make the missing depth** queues all available methods that still need processing; with a method selected, **Make depth for every photo** computes that one for every recorded JPEG of a finished walk with a map. Gaussian depth also requires a trained Gaussian map. Relative previews stretch the colour scale for each frame. The numeric arrays retain the model values. The walk ZIP includes those arrays under `frame-depth-v1-<camera index>/<method>/<frame>.npy`. Models and inference stay on the Mac. Depth Anything runs in the survey's own Python environment; the others use the LingBot environment. Models are kept under `~/Library/Caches/RoomSurvey`.

**Compare with** gives the left and right sides independent sources. The divider supports dragging, arrow keys, Home and End. When a photo is compared, replay uses the rectified crop to align it with the depth pixels.

The Pipeline preset **Depth points** backprojects the numerical arrays into the saved camera poses and uses the recorded colours. Depth Anything fits inverse-depth scale and offset against tracked landmarks. LingBot aligns its scale with landmark depth, as does Apple when the saved walk has relative scale. Only oriented frames with usable depth and points supported by at least two views contribute. Gaussian depth reprojects the trained splats. This point cloud is a visualization in the existing camera coordinate system.

**Processing times** shows the machine's measured wall time, average time per processed frame and throughput. New builds save stage timings with the depth archive. For the original walks the page labels the 24-frame benchmark separately. The depth-cloud report times reading, projection and fusion after depth maps are available.

### Surfaces from depth points

The Pipeline preset **Depth surfaces** builds surfaces from a depth model's points: choose the depth model and the **Surface method**, then **Run to node**. **Planar regions** fits bounded polygons for walls and other flat areas. **Voxel envelope** wraps clusters of observed points in a simplified triangle mesh. Its thickness depends on the voxel size.

**Include ToF returns** is available in metric walks. It pairs range readings with oriented camera poses, uses the measured sensor mount when present, and adds endpoints within two voxel widths of the depth cloud. The result reports accepted and paired returns and identifies a camera-axis approximation. Gaps without supporting observations remain uncertain. Each source, method and ToF setting has a separate cached result in the walk ZIP. Surface method labels and builders are registered in `depth_surfaces.METHODS`.

## Range measurements

The mounted TOF250 responds at 7-bit address 0x52. A recording saves one row per JPEG in timestamps.csv, including camera-relative microseconds, the Pi monotonic time of the encoder callback, the time the range register read completed, and the raw reading. A blank range field means the read failed. New walks also save range.csv, with register reads polled independently at a target of 60 Hz, timestamped before and after each transaction on the Pi. The camera CSV pairs each encoder callback with the most recent completed read within 80 ms. Older walks sampled at JPEG output time. Read timing does not establish the sensor’s internal measurement cadence or hardware synchronization with camera exposure. Median readings were 52 at 50 cm and 104 at 100 cm. Values are kept raw for replay. The tilted sensor measures along its viewing direction. The mapper estimates metric scale from compact, depth-consistent landmark patches near the optical axis when the available ranges span multiple distances and withheld views agree. This estimate assumes a nearly parallel camera and range beam. The map uses relative scale when the range check fails.

With the survey-enabled Linux companion running, the Mac saves the ESP32 attitude quaternion, body-frame specific force and angular rate, height, vertical speed and validity in motion.csv. Times are Pi UART receipt times. Reconstruction associates observations with encoder callbacks, and can orient the map to gravity from consistent rotations about multiple axes. A held-out rotation check rejects weak fits. Walks that turn mostly about the vertical are levelled instead from the IMU up direction of each mapped view: the fit also estimates the camera-to-IMU mount, so a remounted board needs no setting. It keeps the first camera's heading as +Y, and reports its uncertainty, held-out error and the fitted camera pitch under up_fit in survey.json. It rejects fits that withheld views contradict or that leave up uncertain by more than 10°. A recorded level start takes precedence over both. Raw inertial samples remain available for replay. These steps do not integrate acceleration to fill translation gaps.

## Terminal launch and regression

From LiftLab's repository root, which holds the Python environment and `captures/`:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r survey/requirements.txt
cd survey
../.venv/bin/python server.py --pi pi@raspberrypi.local
../.venv/bin/python -m unittest discover
```

The server binds to loopback on port 8779. SSH authentication must already work without an interactive password prompt. Camera diagnostics are in `../captures/room-surveys/camera.log`. **Disconnect** (Setup → Camera) releases the camera.

From the repository root, `python3 tools/test.py survey` runs the same tests side by side, and `python3 tools/test.py` those a change can have touched. `node tools/test_survey_page.cjs` walks the page itself in LiftLab, and `node tools/test_room_survey.cjs` a room into a LiftLab map; both need Chrome.

To compare the same recorded frames on the two computers, run `../.venv/bin/python track_bench.py ../captures/room-surveys/<walk>` from `survey/`. This streams the first 48 downsampled grayscale frames to a temporary NumPy process over SSH. It measures the compute time of spatially distributed 7 × 7 patch matches at 160 × 120. Capture, decoding, transport, pose estimation and reconstruction are outside this timing measurement. Compare the patch counts and the 95th-percentile time with the camera interval.

## Second handheld pass

In a room, **Inspect → Find a photo in the map** finds where a photo was taken: **Find** once, or **Keep finding** as the picture changes. An estimate matches SIFT features to triangulated landmarks and solves the fisheye camera pose on the Mac. The match image and counts refer to the same sampled frame. The blue map marker and direction line appear when the solver has enough geometrically consistent matches spread across the image. Choose the photo on the timeline or the live camera, and change **Matches needed** to compare rejection rates. A new walk records a separate map: use the live camera on the saved one for a second-pass localization experiment.

The HCJ six-pin TOF250 probe uses the Pi Zero header I²C bus 1, with SDA on physical pin 3 (BCM2), SCL on pin 5 (BCM3), and a shared ground. Confirm the sensor variant, pin numbering and logic levels before connecting. The PDF lists 5 V communication levels. Use a bidirectional I²C level shifter when using 5 V sensor-side pull-ups. Mount the optical window beside the camera facing forward and measure their offset. **Read** (Setup → Distance and motion) shows the current paired reading when streaming or probes the register when offline. Compare raw readings with measured ranges before assigning units. The probe is separate from the pose solver and occupancy mapping.

## LiftLab integration

In LiftLab, **Map editor → Map → New… → Room Survey…** opens this page in a window of its own (`js/room-survey.js`). LiftLab serves the page itself (`survey/index.html`, from its site or a local server) and names the companion, this server, with `?companion=http://127.0.0.1:8779`; **Setup → Survey server** changes the address or opens the page in a tab. Every request the page makes goes to that address (`api.js`). Opened from the server itself, the page uses its own address. While the server isn't running the page says how to start it, and carries on by itself once it is.

The window and the page talk in messages, both ways only between this page and its own frame: the page says it is there (`liftlab-survey-ready`: its bar replaces the window's), asks to close, and sends a room (`liftlab-survey-scene`); LiftLab passes on Esc (`liftlab-survey-back`), opens a part of Setup (`liftlab-survey-setup`), and says when the room's LiftLab map exists (`liftlab-survey-made`).

**Create LiftLab map.** It sends what the view shows to LiftLab's Map editor as one model, building the room's surfaces first when nothing solid is shown: surfaces (the room's, the Gaussian surface mesh, depth or landmark surfaces, triangles) collide; points (landmarks, depth points, splat centres, in their colours) and paths (camera paths) are drawn. It goes as the viewer shows it, Z up: levelled by the sensors plus the level set by hand, in metres when the map has a ToF scale; otherwise at an output's own ToF estimate when it has one (the Gaussian mesh casts the paired ToF beams into itself, and the import note says how well that held on held-out beams), or at a size you set. Each triangle faces the walk (the side the camera saw, so a room shows from inside and you can look in from outside). Points far outside the room (beyond the middle 98 % of them, and well away from its surfaces and the walk) are left out, and the import says how many. Confirm **Create world** to save a separate world in the selector. Scans with surfaces collide with their triangles (**Follows model**). Of the room's own surfaces those the photos saw are solid, drawn in their colours; what nobody looked at is faint, and a drone flies through it. Seen and unseen together close the room (with a box around it that isn't drawn): flights start on its clearest floor, and a route stays off everything, the unseen too. A world made before the surfaces were built has to be created again. A world object takes up to 100,000 triangles and 500,000 points.

The page uses LiftLab's design system: its tokens and components (`../css/tokens.css`, `base.css`, `components.css`, which the server also serves at `/css/`) and `look.js`, which gives the page's controls LiftLab's component classes and, inside LiftLab, follows its theme.

The server listens on 127.0.0.1 only and answers pages it serves, LiftLab's site (`https://liftlab.fly`, `https://mrtksn.github.io`) and pages from a local web server (`http://localhost` or `127.0.0.1`, any port). For another page, start it with `--origin URL` (repeatable). Other sites get no CORS headers and their POSTs are refused; requests naming another host are refused, against DNS rebinding. A LiftLab opened as a file can't use it: browsers send the origin `null`, which sandboxed frames on any site also send. Chrome may ask once whether LiftLab's site may reach devices on your local network: allow it.

The standalone dashboard and camera stream use SSH. The optional Pi flight telemetry tap is `liftlab/telemetry-tap.patch`, a change to LiftLab's `runner/pi/dfb_pi.c`; `liftlab/room-survey.js` is the map view's survey overlay. Both move into LiftLab proper as the survey joins the page.

Pass `--output /path/to/room-surveys` to open another capture directory. Captures are local and excluded from Git.

## Surface growth

The Pipeline preset **Landmark surfaces** grows a mesh from the saved landmark observations alone. **Inspect → What's drawn → Only what was built by the timeline's photo** scrubs through the faces as they form and change. Each registered view supplies a camera origin and landmark IDs. Within one frame the nearest observations are processed first. An isolated point starts a zero-area seed. A second point can form an edge. A third non-collinear point can form a triangle. An uncovered landmark can extend the nearest eligible boundary when its 3D distance to the closed edge segment fits the growth distance. A landmark near the middle of an edge can attach even when both endpoints are farther away. Unattached seeds are reconsidered as edges and faces change around them. A ray hitting an existing face before its target defers that observation. Later views can retry the same landmark.

Change **Distance** and press **Build surfaces** to regenerate the mesh from the saved landmarks. The default is 20 cm and each walk saves its own setting. A resulting triangle side can be longer than the growth distance. The limit uses the walk’s measured baseline or validated ToF scale. Hold Command or Option while dragging the view to pan. A walk without a size needs **Set size** first. The surface readout counts triangles, single seeds, open pairs and landmarks still occluded. The landmark layer and walk export include deferred points.

### Gaussian mapping

This is the **Photoreal** result; building it trains locally on the Mac. **Inspect → Photoreal quality** shows a photo kept out of training beside the trained rendering at its registered pose. **Download** has the PLY.

The trainer uses the saved calibration to rectify the fisheye images. It selects registered cameras with full rotations, reserves every tenth view starting at the fifth for evaluation, and triangulates tracks independently in the two neighboring training views. Tracks must agree on depth and pass forward/backward image tracking, parallax and reprojection checks. These points and the original landmarks initialize 1,500 steps of Brush training. Scale and alignment come from the saved map. This experiment holds images out of Gaussian training. The underlying camera reconstruction used the original walk. The model describes appearance in observed regions and does not measure obstacle clearance.

Use Brush v0.3.0 from the [official releases](https://github.com/ArthurBrussee/brush/releases/tag/v0.3.0). Set `ROOM_SURVEY_BRUSH` to the executable, install it on PATH as `brush_app`, or place it in `~/Library/Caches/RoomSurvey/brush-v0.3.0/brush_app`. Trained models remain local to each walk and camera reconstruction. To reproduce the sparse-landmark control, use `python gaussian_map.py brush WALK NEW_OUTPUT --sparse-seed` with the same Brush binary.

### Original DROID-W backend

`python gaussian_map.py prepare-droid WALK NEW_OUTPUT` exports every saved image, including frames without existing poses. It saves the capture timestamp table and a calibrated config for the authors’ RGB loader with Gaussian mapping enabled. The local Brush option uses saved camera poses. DROID-W estimates a new trajectory and depth using its learned tracker.

For an installation of [the authors’ code](https://github.com/MoyangLi00/DROID-W) at revision `c3414af6047d06bafc1a6645d09f23247f3b2cdc`, follow its CUDA and pretrained-weight setup. From that checkout, run `python run.py --config /absolute/path/to/export/walk.yaml`. If the prepared folder moves, update `data.input_folder` in its config. The upstream run writes keyframe depths and poses to `video.npz` and the Gaussian model to `final_gs.ply`. Preparing the export requires no GPU or network.

### LingBot-Map on Apple Silicon

Run the Pipeline preset **LingBot-Map** on a finished walk, once per saved calibration. The blue line connects predicted camera positions. Inference takes rectified RGB images and estimates a trajectory in its own relative coordinates. It uses every eighth image plus the finish, including images without registered camera poses. ToF and inertial streams are available in the recording and are independent of this estimate.

The tested runtime is arm64 Python 3.11, torch 2.8.0 and torchvision 0.23.0. The server expects the following local layout under `~/Library/Caches/RoomSurvey/lingbot`:

- `source/` is [LingBot-Map](https://github.com/Robbyant/lingbot-map) at `b9dd1b1de535e6d36e777fb42b8433c781bfd783`.
- `lingbot-map.pt` is the [balanced pretrained checkpoint](https://huggingface.co/robbyant/lingbot-map).
- `env/` is a Python virtual environment with torch, torchvision, einops, scipy, numpy, pillow, opencv-python, tqdm, safetensors, huggingface_hub and omegaconf.

The runner uses native PyTorch attention at 224 × 168, two initialization frames, a sliding attention window of eight, and two camera refinement iterations. It assembles the complex rotary table on the CPU before passing it to Metal. PyTorch CPU fallback is enabled for unsupported operations. The point cloud keeps positive depths with confidence above 1.5 and samples a four-pixel grid. The standalone HTML viewer displays one in three of those points. The PLY export contains the full filtered cloud. The walk ZIP includes per-pixel depth and confidence, predicted pinhole intrinsics, camera-to-world poses, and source frame names in `predictions.npz`.

## Gaussian surface mesh

This is the **Mesh** result. Its PLY (**Download**) has indexed triangles in the same coordinates and units as the saved splats.

Extraction runs locally on the Mac CPU and reuses the trained Brush PLY. Up to 120 registered camera poses render visibility-weighted depth. Each accepted return needs agreement from two other views with parallax. Truncated signed-distance fusion, masked Marching Cubes, connected plane fitting and quadric simplification produce the mesh. Openings in the mesh indicate missing surface evidence. Wall and furniture orientation comes from the fitted geometry.

The range check uses valid ToF readings paired within 80 ms of a camera callback, counts first mesh hits, and reports the median and 80th-percentile range differences. For relative maps, alternating eligible frames estimate a provisional scale for the check. Remaining frames measure agreement. The exported coordinates stay in the original map units. A metric map can itself have a ToF-derived scale. For a measured mount, place `tof-extrinsics.json` in the walk directory before extraction with `direction` (a 3-vector) and `origin_m` (a 3-vector in metres), both in rectified camera coordinates, right/down/forward. With no mount file, the check assumes a beam through the camera centre. A nonzero measured offset requires a metric map. The walk's Gaussian artifact folder contains the mesh and its JSON report under `mesh-v1/`.

With the mesh shown, **Inspect → Distance readings** draws the returns on it. **Validation misses** isolates reserved frames whose beam misses every triangle. Select a photo or use **Next** to see the recorded photo, measured endpoint and first mesh intersection. **All paired readings** includes the independent split used to fit provisional scale on relative walks. The markers show sightlines from registered poses and are drawn over the mesh for inspection.

### Walk clearance

This is the **Free space** result. **Inspect → Clearance** has a coloured strip of the walk to scrub, the camera-centred enclosing radius (including propellers) and an extra margin. The strip reports a result at each frame with a supported pose. Radius changes reuse the saved grid.

The Mac integrates multi-view-consistent rendered depths and timestamped ToF returns in a metric voxel grid around the walk. Ranges use the independent log when present, otherwise the frame-paired measurements. Short gaps between registered poses use bounded position and rotation interpolation. Longer gaps keep their unknown pose. Cells near rays from two viewpoint groups can count as observed free, and range or depth endpoints count as occupied. The report distinguishes overlap with an occupied cell, overlap with unknown space, and a sphere contained in observed free cells. These are recorded-frame estimates. Between-frame clearance and current room conditions require separate checks.

The grid download is a NumPy archive with XYZ-ordered cells (0 unknown, 1 observed free, 2 occupied), origin in metres at the first cell's lower corner, voxel size, and metres per map unit. Relative maps need a validated provisional ToF scale or a measured baseline. The report identifies the scale and whether the beam uses measured extrinsics or the camera-axis approximation.
