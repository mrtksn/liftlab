# Object library

The **Object library** holds the 3D models you imported. It is one window, opened from **Airframe → Add a part** (Import 3D object… and Object library…) and from **Map editor → Objects** (Import… and Library…), with two steps: the gallery and the settings.

**The gallery** (`js/object-library.js`) shows every object in 3D on its own card. Drag a card to turn it, pinch (or Ctrl + wheel) to zoom; with the keyboard the arrows turn it and + and − zoom. **Choose**, or a click on the picture, goes on to the settings. **Import 3D object…** reads a GLB, glTF, OBJ or STL (select a glTF's buffers and textures with its main file); a file that was read is in the library at once and goes straight to the settings. **×** removes an entry, with an Undo; copies already placed and their files stay. A box to filter by name shows once there are more than eight.

**Settings** (`js/object-settings.js`) has the object in a 3D view of its own beside its settings, and the button that places it: **Place on the map**, **Attach to drone**, **Save copy** (a part opened again with **Edit object copy…**) or **Create map** (a survey's room). Nothing is on the map or the drone before that button; Cancel or Esc leaves both as they were.

- **Name, file units, up in file, longest side**: what the file holds and how big it is.
- **Position, on the map**: X, Y and the height of its lowest point, and its rotation. The view shows what stands around that place, seen through; **Put on top of what is there** lifts it onto a roof or an object.
- **Position, on a drone**: what it is attached to, the point it is held by, its place from the hub and its rotation. Until it is moved, an object on the frame hangs right under what is there. The view shows the drone, seen through. Battery copies join the power model when wired in **Computers → Power**; wing copies use the airfoil model on their bounding dimensions.
- **On the drone**: Payload (at first), Battery or Wing, category, weight, center of mass, named mounting points and the drag/polar editor.
- **Solid shape**: the collision choices below.

**Save to library** keeps these settings as the start of the next copies; copies already placed never change. The map and the drones each have their own start: size, solid shape and rotation for the map, and size, weight, points and use for a drone. A newly imported object's entry follows its settings without asking. The same button on a part in Airframe does it for that part.

After placing, map copies are edited in the Map editor's **Transform**, **Collision** and **Animation** ([Map animation](world-animation.md)), drone parts in Airframe.

A program can start the same import with its file and defaults: the Room Survey (`survey/`, Map editor → Map → New… → Room Survey…) sends a scanned room as a Z-up OBJ in metres or a custom size, and its copy uses **Follows model** collisions, since a room's walls are open surfaces.

## How the pictures are drawn

`js/object-preview.js` (the Drone gallery's pictures are its too) has one WebGL renderer for all of them, made when the window opens and gone, with all it holds, when it closes. It draws the pictures one after the other and copies each to its card's own canvas, so a library of any size takes one context. A model is read when its card is first seen, one at a time; at most `OBJECT_GALLERY_KEEP` stay in memory, and a card whose model was let go keeps its last picture. A scan's points and lines and a surveyed room's faint surfaces are drawn as on the map.

The previews never touch the simulator's scene: the simulated drone finds its position from pictures of the floor, so nothing may be added there. A model is read again from its file, drawn with the previews' own materials in the theme's colours, and lit from behind the viewer.

## Collision choices

- **Follows model** uses the original triangle surfaces for contacts, collision rays and radio obstruction. Closed meshes enclose a volume; an open mesh acts as a surface. The blue indicator draws those triangles, rather than a box approximation. This applies to static map objects, imported drone shapes, cable-ball/fleet contacts and released imported cargo.
- **Filled boxes** uses the existing surface sampling, outside flood fill and merged voxel boxes. **Coarse / Medium / Fine** start with 16 / 32 / 64 cells on the longest side, falling back to coarser geometry above 6000 boxes. Blue indicators draw the boxes used by physics.

Box mode is the compatible default for existing copies. Collision settings belong to the copy. Hiding the indicator leaves physics enabled. Scaling carries collision geometry, center of mass and mounting points together. Mesh geometry retains triangle topology; it cannot restore detail absent from a low-poly source.

The physics solver still samples drone/loose-body contacts and approximates articulated impact response. Mesh-to-mesh contact response is sampled; this is not a replacement for a full continuous collision solver. Mass, inertia and default center of mass remain estimates from uniform-density voxel volume, independent of the chosen collision surface. Drag uses bounding dimensions; wing aerodynamics use the existing polar. Initial weight estimates 200 kg/m³, bounded to 5 g–20 kg, until explicitly edited. Current imports limit source files to 128 MB and geometry to 100,000 triangles. Very detailed geometry increases simulation and storage cost.

## Persistence and compatibility

Library metadata and original model/buffer/texture files use IndexedDB. Copies retain their own physical geometry/settings in designs or maps. Portable designs/maps include original files and mesh collision data; validation rejects malformed meshes before applying them. Undo keeps geometry/settings without duplicating source bytes.

Old imported-part templates migrate into this library with their saved drone-use defaults; the old storage remains as a backup. Model assets already on maps and drones are adopted into the common library. **Save to library** on a part saves its settings for the next drone copies; it alters neither existing copies nor the entry's own size. Removing a library entry retains files and existing copies, including saved maps. Removal is remembered so automatic migration does not recreate the deleted entry. Unreferenced retained files are not currently garbage-collected.

Missing original files leave saved collision geometry usable; source editing or new placement reports that the original is missing. Browser storage failures are reported. Export important designs/maps before clearing site data.

## Regression coverage

`tools/test_object_library.cjs` covers the import into the library, the settings for the drone and the map, independent copies, battery/drag/mounts, actual mesh indicators, rotated mesh contacts, sloped normals, empty bounding-box corners, open-surface crossing, triangle rays, cancel, portable mesh validation and deletion/reload retention. Existing imported-part and map suites cover real formats/textures, numerical mass/inertia, attachment trees, flight, exports, cold browsers and responsive previews.
