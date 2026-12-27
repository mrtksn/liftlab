# Maps and map files

**Map** in the top bar opens a map. The **Map editor** has the rest: its **Map** tab lists the maps and opens, makes, renames, saves, deletes, imports and exports them; **Objects** opens the shared Object library, places models and lists what is on the map; **Environment** has the wind, air, light and fields (the Simulator has the same tab, to change them while flying); **Seeds** has the seeds. The selected copy's position, rotation and scale are in **Transform**, its collision geometry and its grip in **Collision**, its motion and sounds in **Animation**. **+ Box** and **+ Ramp** make a plain solid of any size, a ramp as steep as its height and its length. File units/orientation belong to the shared library import overlay.

## Saving and switching

- Save keeps the changes in the open saved map; Save as… makes a separate one. A built-in map can't be saved over. Editing the name renames the saved map at once; a name another map has gets a number.
- Saved maps appear alongside the built-in ones in the list: Open field, Parkour city and Full-scale city, which the code lays out, and those that come as map files (below).
- A map keeps the base layout/seed, placed objects and solid shapes, random seeds and environment settings. Each saved map owns copies of its model files, so deleting an active object does not damage saved maps.
- Switching maps replaces the objects and resets every flight. Drone designs, selection and pause state stay in place. Clear targets stay unchanged; blocked targets follow the usual reset fallback to the start plaza.
- Built-in maps clear imported objects. Seeds → Another city changes the generated city seed and keeps the current objects.
- Opening another map, making one or importing one asks first when the open map has changes that aren't saved (`mapLeave` in `js/maps.js`): save them, drop them or stay. For a built-in map the code lays out, only its added objects count.
- Reset map goes back to the last save, or for a built-in map to how it comes: seed 1, the default environment and seeds, no objects (a map that comes as a file: as in the file).
- Deleting the open map opens the built-in map it was made on. Save seeds keeps only the layout/seeds/environment, as before.

Saved maps live in this browser's IndexedDB. The open map still uses the existing fleet save, including the selected map ID. Clearing site data can remove both; export important maps.

## Maps LiftLab comes with

`defaults/maps/ID.liftlab-map.json` is a map file as Export… makes it, and `maps` in `defaults/index.json` lists it (`id`, `name`, `about`): that is all another built-in map takes, and then `python3 tools/stamp_ui_assets.py`. It is loaded when it is opened. Its models stay out of the Object library.

**Courtyard** is made of objects modelled in Blender, with pictures on them that a drone's cameras can follow: walls, a stone arch, a pergola to fly through, a fountain, a market stall, trees. To change it, run `tools/courtyard_blender.py` in Blender (it says how), which writes the models and what stands where, then put the map together:

```bash
node tools/make_map.cjs FOLDER "Courtyard" defaults/maps/courtyard.liftlab-map.json
```

`tools/make_map.cjs` does that for any folder of `.glb` models with a `layout.json`.

## Export and import

Export… downloads the open map, including edits made since the last save, as `.liftlab-map.json`. Import… loads that file and adds a saved map to the list when storage is available. Use these files to move maps between browsers or computers.

Version 1 files contain `format: "liftlab-map"`, a name, a `world` snapshot (`map`, `objects`, `seeds`, `environment`), and `files`. (`world` is the code's older name for the open map; it stays in files, saved data and ids.) Each model file group has its original file names and base64-encoded model/buffer/texture bytes. Imported file IDs are regenerated to avoid overwriting other local assets. Drone designs, programs and recordings are not part of the map file.

The complete JSON structure, transforms, collision boxes/triangle meshes, seeds, environment and embedded-data encoding are validated before changing the open map. Unsupported versions and invalid data produce a message. The file limit is 128 MB; there are limits of 1000 objects, 6000 collision boxes per object and 600000 boxes in total, and 100,000 triangles per mesh.

When an original model is already missing, saving/exporting keeps its collision boxes and reports the limitation. Those objects can move but cannot turn or resize. Import can still apply a map if browser storage fails, with a message asking you to keep the imported file. A failed save leaves the library unchanged.

## Regression checks

`node tools/test_world_objects.cjs` covers the editor plus map save/update/copy, renaming, leaving unsaved changes, reset, delete, switching, reload, asset retention, fresh-browser portable imports, glTF buffers/textures, collision shapes, malformed-file rejection, browser quota failures and phone layout. `node tools/test_world_view.cjs` checks the view with no drone selected, the Map editor tab, controls, defaults, reload and responsive themes. Refresh static asset fingerprints with `python3 tools/stamp_ui_assets.py` after source/CSS edits.
