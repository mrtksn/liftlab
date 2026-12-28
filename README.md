# LiftLab

Repository: [mrtksn/liftlab](https://github.com/mrtksn/liftlab). Live at <https://liftlab.fly/app> (and <https://mrtksn.github.io/liftlab/>).

Design a drone or a robot on wheels, try it in a 3D simulator, and run the real one with the same program. You attach motors, servo joints, rigid masses, masses on cables and sensors, anything on anything; the airframe check says whether the layout can hover and how much control is left on each axis, or how fast and how steep a robot on wheels can drive. A **program** in C-like formulas flies it. The simulator runs that program through the same runtime as the drone's ESP32 and Raspberry Pi.

Guides:
- **The drone's program:** [the FC lab](docs/fc-lab.md) (write it, try it, send it), [the runtime](docs/fc-runtime.md), [LiftLab's flight program](docs/flight-program.md), [its flying commands](docs/fly-commands.md), [the driving program](docs/drive-program.md), [the balancing program](docs/balance-program.md), [auto-tune](docs/autotune.md), [flight logs](docs/flight-log.md).
- **The real drone:** [who does what](docs/who-does-what.md): the ESP32, the Pi, the ground; [boards](docs/boards.md), [wiring and sensor drivers](docs/hardware-wiring.md), [the drone link: any radio](docs/drone-link.md), [LiftLab on the drone's Pi](docs/pi-suite.md), [ESC sniffer](docs/esc-sniffer.md), [signal workbench](docs/signal-workbench.md), [Room Survey](survey/README.md).
- **The devices:** [boards, sensors, motors, wheels, batteries, latches and radios as code](docs/types.md), and making your own.
- **The simulator:** [physics](docs/simulation-physics.md), [performance](docs/simulation-performance.md), [several drones](docs/multi-drone.md), [maps](docs/maps.md), [routes](docs/map-navigation.md).
- **The site:** [publishing it](docs/deployment.md), [UI components](docs/ui-design-system.md).

## Run it

Open `index.html` in a browser. There is no build step. It needs an internet connection to load three.js (r128, from cdnjs) and the Google Fonts it uses.

The top row is the same in every view: the logo (hover it for the build number, which also shows for a second as the page opens), the views, the drone, Console and Stop motors. On a narrower window the drone goes to the row under it. The controls:
- **Selected drone:** choose a drone from the dropdown, or click/tap its body in the view. Both sidebars, pilot controls, charts, AI chats and editing follow this selection. Hover shows a craft outline and name. Click empty space or choose No drone selected in the dropdown to deselect; orbit drags and editor handles keep their gestures. Switching preserves each drone's flight, program and undo. Name an instance in Airframe → Design; × removes it from the map while keeping saved library designs.
- **Drone gallery** in the top bar is where drones are named, saved, added, shared, imported and exported. *On the map* has the drones there are: click a picture to select one, × takes it off. *My drones* has the ones you saved and *Layouts* the ones LiftLab comes with, each in 3D with its size, mass, motors, thrust and battery (what the simulator would fly); **Add** puts one on the map beside the others, which keep their designs and flights. More in [Saved drones, undo and redo](#saved-drones-undo-and-redo).

- **Map:** opens a map, built-in or saved. Everything else about maps is in the **Map editor**, a tab beside Simulator and FC lab: the 3D view with the map's tools in place of the drone's. Its panels work like the Simulator's: drag a tab to move it, **⋮** hides tabs, floats the 3D view or resets the layout, and the layout is kept apart from the Simulator's. On the left are the map's tabs: **Map** (the list of maps, and the open one's name, saving and export), **Objects** (add, find and select), **Environment** (wind, air, light, effects on drones, fields) and **Seeds**. On the right are the selected object's: **Transform**, **Collision** and **Animation**. The simulation pauses while you edit; ▶ lets it run there too, to try the wind, say, with the objects held still. Going back to the Simulator selects the drone you left.
- **Environment**, a tab on the right beside Control, has the open map's wind, air, light, effects on drones and fields, to change while you fly. It is the Map editor's own tab, with the same values.
- **Simulation:** at the top right of the 3D view, ▶ / ❚❚ runs and pauses (**K**), ↺ (or **R**) resets the selected drone; held for 650 ms it resets all drones and the shared clock, as a click does with no drone selected. The speed (0.25x / 0.5x / 1x) is in **Settings → View**. Play/pause and speed apply to all drones; they fly on the same map and can collide. Every flight starts on the ground with the motors stopped; its program's own Run, Arm and take-off fly it, as on the real one.

A design is the whole drone: the airframe, its flight computers and the program they run. A layout comes with an ESP32, a Pi Zero and LiftLab's flight program; the **Rover** with an ESP32 and the [driving program](docs/drive-program.md); **Strider**, which stands on two wheeled legs, with an ESP32-S3 and the [balancing program](docs/balance-program.md). **Blank** is a bare frame with a battery and an IMU; it opens in edit mode, resting on the ground, for you to add motors to. Before a sidebar/file/shared-link operation replaces the selected airframe, if it has changes you haven't saved, you're asked first: save it (under a name you give, never over a different design), don't save, or cancel. Opening a saved design or a design file asks the same.

**Camera.** Drag to rotate; hold **Ctrl** or **Command** while dragging to pan; scroll to zoom. On touch screens, use one finger to rotate, two fingers to pan, and pinch to zoom. **Settings → Center view** recentres the selected drone, or all of them with none selected.

**Sound.** The speaker button on the view (or **M**) turns it on; it's off until you do, and the button lights up while there's sound. Selection adds no cue: motor voices enter and leave with a short fade. With a selected drone you hear that craft; with none selected, all of them. Playback speed changes pitch and effect timing: at 0.25x sounds are a quarter of the pitch and last four times as long; real-device telemetry stays at normal speed. Nothing is recorded: it's made from the simulation as it runs (Web Audio). Each motor has the hum of its blades passing (rpm/60 × 2 blades, with harmonics), its electrical whine (rpm/60 × 7 pole pairs, louder with current) and the rush of its wash (with thrust), as loud as it works, panned to where it sits from the camera and quieter further away; motors at slightly different speeds beat against each other, as real ones do. A servo whines while it moves, higher and louder the faster. A latch whirrs, then clunks shut or clicks open; a broken prop clatters; a crash thuds as hard as it hit; arming plays the ESCs' three rising beeps; under 20% battery a beeper sounds every few seconds. Paused or editing, it goes quiet.

**Phone layout.** The page uses the **Phone** layout while the view is taller than it is wide or 640 px wide or less (Auto: it follows the window as a phone turns or the window is resized), the **Full** one otherwise; **Settings → View → Layout** picks Auto, Phone or Full, and it's remembered. Phone: the header has the map beside the console, and the drone, the Drone gallery and Connect to drone in a row under it; its own buttons on the view (the flight pads with Arm and Take off between them, Home, Poke, Record and Replay); no key hints; the view starts with the Phone set (the drone, its thrust, target and forward arrow, the trail and shadow; no readouts, legend or view controls), and Settings opens as a sheet at the bottom of the screen. Each layout keeps its own buttons and its own choice of what the view draws. A touch screen never shows the Keys tab or key hints, in either layout. **View controls** (the axes and camera buttons) is a layer of its own.

**Which way is forward.** A red arrow on the hub points to the drone's nose (red, as the X axis on the orientation triad). A fainter red arrow beside the drone, level and just outside the props, shows the way the forward key moves it: the heading it holds (with navigation), or its nose (without). **Settings → Forward** turns it off.

**Settings**, at the top right of the 3D view, has three tabs: **View** (the simulation's speed, the camera, the layout, what is drawn), **Buttons** and **Keys**.

**Buttons.** Every button on the view is yours to change, the ones LiftLab starts with too. **Edit on the view**, then drag a button to move it (it lines up with the others; hold Alt to place it freely), pull its corners to size it, or drop it into the row at the top. Click one for what it does, its title (and its title while on), key, shape, colour and whether it asks for a second press. The arrow keys nudge it, Delete removes it, Ctrl/Command-Z undoes. **+ Add a button…** offers every control of the drone's flight program (Arm, Take off, the sticks, its moves and settings), by the program's own names and in its own groups, Run and Stop motors, a command to the drone's Pi, the speeds, the camera views, each thing the view draws, and plain text. **Presets** are whole sets: Standard, Flight only, Keys only, and the ones you save. A button's settings link to its control and to the functions that read it in the FC lab. [More](docs/view-buttons.md).

**Arm** and **Take off** on the view are the program's own. In the simulator Arm also runs the program and the simulation. With the real drone connected both ask for a second press, as does Armed (which stops the motors) in flight; landing doesn't. **Press twice** in the button's settings changes that.

**Settings → Keys** lists every key; click one to change it. A removed button's key still works. It also picks the sticks' layout: **Handset** (the default: W/S climb and descend, A/D turn, the arrows move, as the left and right sticks of a Mode 2 radio, the command module's keys and most drone simulators), **Game** (W A S D move, the arrows climb and turn; the move pad goes to the left), or **Intuitive** (W/S climb and descend, A/D move left/right; ↑/↓ move forward/back, ←/→ turn left/right). Intuitive's left pad combines altitude and sideways movement; its right pad combines forward/back and turning. The pads follow the keys. The choice is kept in this browser. The flight keys don't take keys a focused control needs: Space and Enter press a focused button or tick a box, arrows move a focused slider, and the tabs move with ←/→. Selects that reset the flight (the map, a task's board) apply a keyboard change on Enter or when you leave them, so stepping through them with the arrows doesn't reset anything.

**Poke** is with the flight controls on the 3D view, beside Hold and Home.

**Record and Replay** are with them. **Record** starts every flight again and records your inputs: the keys and pads held, speed, Hold, Go to, Home, Poke, the latches, resets and the environment fields. Each input is stored with the physics step it happened on. Press it again to stop; the take is kept in this browser. **Replay** puts the map back as it was recorded and starts it again: the seeds, map layout, environment, and each drone's speed. It then makes the same inputs on the same steps, at any playback speed. The drone design and its code are whatever is loaded now, so you can change a design and fly the same flight through the same gusts and sensor noise. A replay with nothing changed matches the recording exactly. While it plays, a bar takes the place of the buttons at the bottom middle:
- restart, play/pause, and a timeline (dragging it jumps there by playing again from the start as fast as possible);
- **Inputs at**: when the first input comes after the start, as recorded unless you change it;
- **Flown by** (with two or more drones): the drone that was recorded, the selected drone, or every drone at once;
- the recordings menu: pick, rename, save as a file, open a file, delete.

A replay pauses at the end of the recording. Pressing any flight control yourself ends the replay, and you fly on from there.

A **crash** shows as a small banner above the flight controls, with the reason and a Reset button (or **R**). Nothing covers the view: the motors stop, and the physics keeps running, so the drone tumbles and falls until you reset. You can still orbit the camera to look at the wreck.

## Flying it

A program has its own controls: knobs, switches, buttons and sliders, in the **Control** tab. Sliders marked as a stick are also moved by the keys, the pads on the 3D view and a gamepad. LiftLab's flight program takes off, holds its position with a flow camera and a rangefinder, and lands: **Run**, then its **Arm** and take-off.

| Key | Action |
|---|---|
| W / S | Climb / descend |
| A / D | Turn left / right |
| ↑ / ↓ | Forward / back |
| ← / → | Left / right |
| 1 / 2 / 3 | Gentle / Normal / Sport |
| C | Chase camera: keep the view behind the drone |
| G | The chosen latch: drop what it holds, or close on what's within its reach |
| E | Edit mode: select and drag parts in the 3D view |
| P (hold) | Charge a poke; release to hit |
| K | Pause / run |
| R | Reset |

(The Handset layout; **Settings → Keys** has the others.) In the simulator **Go to** (T) and a click on the view sends it to a spot, round what is in the way; Home finds its way back the same way ([more](docs/map-navigation.md)). These move the program's own sticks, and any key takes over.

**Typing numbers.** Every slider has a box beside it, and what you type there isn't held to the slider's range.

## The real drone

**Ground → Connect to drone** opens one link, and everything in LiftLab then shows and drives the drone: its program's controls, the motor test, the charts, the FC lab, flight logs. The simulation pauses meanwhile. The link runs over **any of seven carriers**: Wi-Fi, ExpressLRS, ESP-NOW, Bluetooth LE, nRF24L01+, a serial line (a cable, fibre, a laser, a radio modem) and MQTT. Turn on several, in the order you prefer: the first that works carries the link, and the others stand by. On a slow one, each link's settings cut the telemetry or leave out logs and files; the controls always go first. See [docs/drone-link.md](docs/drone-link.md).

## The map

**Map** in the top bar, or the list in the Map editor's **Map** tab, picks where the drone flies:
- **Open field:** flat ground, nothing else.
- **Parkour city** (the default): a compact city about 1:8 around an open plaza at the start point. Next to the plaza are low obstacles: rows of gates to fly through, platforms on stilts to fly under or land on, tunnels, steps and low walls. Further out are towers, stepped and L-shaped buildings, some joined by bridges. Streets are 1.3 to 2.5 m wide and towers reach about 10 m.
- **Full-scale city:** the same layout at real size (×8): streets 10 to 20 m wide, towers up to 80 m.

Map editor → Seeds → **Another city** builds another one from a new random seed. The same seed always gives the same city, and the choice is remembered.

**Your own maps.** The Map editor's **Map** tab lists the built-in maps and yours: click one to open it, × deletes it. **New…** starts an empty map, or one from a room in Room Survey. A map keeps its layout, objects, seeds and environment. **Save** keeps your changes in the open map, **Save as…** makes another one of it, and editing its name renames it; a built-in map stays as it comes, so it only has **Save as…**. **Reset map** goes back to how the open map was last saved, or to how a built-in one comes. Opening another map with changes you haven't saved asks first. **Export…** downloads a portable `.liftlab-map.json` file with the original models, buffers and textures. **Import…** loads it and adds it to the list. Map changes reset every flight; drones and their designs stay in the simulation. Built-in maps start without imported objects. See [map files and storage](docs/maps.md).

<a id="seeds"></a>**Seeds.** Everything random in a flight comes from the map's seeds, so starting the map again with the same seeds gives the same flight, down to the last bit. Map editor → **Seeds** shows them:
- **City layout:** the buildings;
- **Sensor noise:** noise, bias and drift of the flight sensors, the health sensors, and motor vibration;
- **Gusts, eddies and pokes:** turbulence, the air churned at each rotor, and which way a poke hits;
- **Motor and prop differences:** each motor and prop's small differences from its card;

Each seed drives only its own part. Gusts don't change when a sensor is fitted, and the noise of one sensor doesn't change when another is added. Type a seed to change it; a city seed rebuilds the city and restarts the flights, the others take effect straight away. **Another city** changes only the city's seed; **Randomize all** gives every seed a new value. Both restart the flights. **Save seeds** keeps the seeds with the map layout and environment under a name; **Load** brings them back and restarts every flight. Recordings carry their seeds, and **Reset map** (Map tab) restores the seeds as well. Changing the map restarts all drones at their targets (or the plaza if blocked). Reset starts the drone at its target, unless the target is inside or against a building (say, after crashing into one): then it starts again at the start point. Everything is a plain box, with no textures (`js/terrain.js`).

<a id="objects"></a>**Objects.** You can add 3D models of your own to any map, the open field included. The **Map editor** tab pauses the simulation, as the drone's Edit mode does. Then:
- **Import…** in the Objects tab reads a glTF/GLB, OBJ or STL file, from Blender or any other 3D tool. A `.gltf` needs its `.bin` and textures picked along with it. The model is placed where the view is centred, standing on the ground. glTF and OBJ files are read Y-up and STL files Z-up; **Up in file** switches this.
- **Size:** the file's units are guessed: STL files over 20 units across, and anything over 400 units, are read as millimetres, the rest as metres. **File units** corrects the guess, or takes any scale.
- **+ Box** and **+ Ramp** make a plain solid of any size: a platform, a kerb, a slope to climb. **Grip** (Collision tab) is an object's own; the floor's is in Environment.
- **Moving and turning:** click an object, in the view or in the Objects tab's list, to select it, then drag the handles, as on the airframe: arrows move along one axis, squares move in a plane, and the ring turns it about the vertical. Steps are 5 cm (50 cm in the full-scale city) and 5°; hold **Shift** for a tenth of the step, or 1°. The Transform tab takes exact positions, angles and sizes, and also has **Place on ground**, **Duplicate** and **Remove**. **Esc** deselects.

Objects are made solid the simple way. The model is cut into voxels: its longest side into 16, 32 or 64 (**Collision** tab → Solid shape: Coarse, Medium or Fine). Every voxel its surface passes through is solid, and so is everything a closed surface encloses; an open surface, such as a single wall, stays a shell at least one voxel thick. A surveyed room is solid only where its photos saw a surface, and its boxes follow that without filling the room. Runs of solid voxels are then merged into as few boxes as possible, at most 6000 per object (past that, the next coarser detail is used). The boxes join the city's, so everything above applies to objects too: collisions, prop strikes, sensors, ground effect and see-through fading. The Collision tab draws the solid shape over the selected object; **Solid shape** in the bar over the view keeps it there on the other tabs. Moving an object carries its boxes along; turning or resizing it rebuilds them. When you leave the Map editor (or press ▶ in it), any drone left inside an object starts again.

Objects are saved with the map. Their solid shapes are saved in the map itself, and the model files in this browser's IndexedDB. If the files aren't there (another browser, or cleared site data), an object is drawn as its boxes: you can still move it, but not turn or resize it. Saved seeds and recordings don't include objects; a replay runs among whatever objects are on the map, and editing an object ends a recording or a replay (`js/world-objects.js`, `js/world-edit.js`).

**Collisions.** Drones collide with each other through their bodies, arms and attached components, with spinning-prop strikes causing damage; see [collision approximations](docs/multi-drone.md#collisions). The airframe touches terrain through small spheres: the hub, each motor and servo, points along the arms, every box mass, rods along their length, and the sensors. A small box is its corners; a bigger one (a wing, a long battery, the frame shaped as a wing) is spread over its whole surface, no more than about 5 cm apart (a thin plate as spheres as thick as it), so a building's edge can't slip between its corners. Any of them inside the ground or a building gets the ground-contact spring, turned to face that surface, and holds there by its grip until it slips: a robot stands still on a slope its grip can hold, and is carried along by what moves under it. Wheels touch with their own round shape. A part that hits a thin wall or slab hard is pushed back out the side it came in by, so it never tunnels through. Hitting anything (the ground, a roof, a wall) faster than 3 m/s is a crash. Bumping into a wall slower isn't, but the props usually won't survive it, and coming down tilted after one broke is a crash. All of it holds for a surveyed room's surfaces too.

**Props are fragile.** Each prop's rim is checked at 16 points. If a spinning prop touches anything, it breaks:
- the motor keeps spinning a stub, with no thrust and almost no drag;
- the frame shakes from the stub's imbalance, which the IMU feels;
- the view shows a red stub;
- the Health panel says "prop broken" and logs what it hit.

A quad that clips a wall usually loses its front props and flips. You can also break a prop on demand from the motor's Break… menu. Reset or Repair all fits new props.

**Sensors see the city.**
- The rangefinder and optical flow measure the distance along their beam to whatever is there (a roof or a wall), not the height above the street. A drone holding its height on a rangefinder therefore jumps up when it crosses a roof, as a real one would.
- Ground effect works over rooftops too.
- The barometer and GPS are unaffected.

**In the view:**
- Buildings between the camera and the drone turn see-through.
- A soft shadow under the drone, on the street or a roof, helps judge height. Its switch is Shadow in Settings → View.
- In the full-scale city, the view reaches further and you can zoom out to 300 m.

**Imported drone parts.** Airframe → Add a part → **Import 3D object…** imports GLB/glTF, OBJ or STL as a rigid mass using the map objects' voxel solidity. Its settings show it in 3D on the drone, where you size and place it, inspect its collision boxes, set its weight, name and category, and choose its center of mass and any named mounting points. The [Object library](docs/object-library.md) keeps it, in a 3D gallery, for the next drone or map. Existing rigid parts also expose CoM and mounting-point editors; frame controls are in Tune. Design files and shared codes include the original model assets. See [imported parts, coordinates and storage](docs/imported-parts.md).

## Flight computers

The **Computers** tab manages the electronics as Airframe manages parts: a row per board, power source, sensor, other electronic part and wire run. Open a row for its settings, and the 3D view pulls the electronics apart, closes in on it and draws its wires from the pins they leave. **Wiring** lists every wire, each pin named. **Architecture** is where parts, computers and jobs come onto the drone and off it; **Library…** has the kinds there are, to change or make; **FC lab** opens the design's program.

- **Boards:** ESP32, ESP32-S3, ESP32-C3 (microcontrollers), Raspberry Pi Zero, Zero 2 W or 4. Up to four. The default is an ESP32 and a Pi Zero.
- **Architecture:** which computer does which job, on the drone and on the ground; **Edit…** opens the picture, where a job is dragged to another computer and an arrangement is kept with a name ([docs/who-does-what.md](docs/who-does-what.md)). The **flight program** runs on a microcontroller: the program's fast part (`tick`, 1000 times a second; 250 on a C3), with the sensors and the motor and servo outputs. The **Pi program, camera and link** run on a Pi: the program's slow part (`pi`: position, take-off, landing), the flow camera, and the drone's end of the link.
- **Jobs of your own:** a function or a program of yours that runs beside the flight program, on the Pi or on the ground, and may set its controls. Drag it to another computer and its code goes along: [jobs](docs/jobs.md).
- **Install…** puts a board's part on the real one (below).

There is no flight control in LiftLab or in the firmware. The program does all of it: estimating, holding, mixing, arming and failsafes ([docs/fc-runtime.md](docs/fc-runtime.md)). Its mixer comes from the design, for any number of motors and servos. The simulator runs it through the same C as the drone (`runner/fc/rt_core.c`, as WebAssembly) and supplies what the hardware would: sensor readings at their rates and delays, and the physics.

## Installing on real boards

**Install…** on a board in the Computers tab opens a guide for that board: its steps in a list, one of them on screen, **Back** and **Next** under it. Any step can be opened from the list. A step says one thing to do and has the button or the command that does it; what only some people need (it can't connect, options, doing it by hand) is folded under it. While the board is being written the guide stays where it is.

**An ESP32, ESP32-S3 or ESP32-C3** (the flight controller, or a link's radio) is installed from the page, over USB, in Chrome or Edge on a computer (Web Serial; not Safari, Firefox, phones or tablets):
1. **Plug in:** props off, the battery unplugged (or the ESCs' 5 V wire off the board) while the USB cable is in.
2. **Firmware.** **Install over USB** asks which port, restarts the board into its bootloader (hold **BOOT** if it can't) and writes the firmware in `firmware/` with Espressif's flasher, esptool-js (`js/vendor/esptool.js`, loaded only then), checking it against the board's own MD5 of what it wrote. It checks the chip first: if it differs from the selected board it writes nothing. Both the application and bootloader image headers must match the selected chip. It writes the three parts at their offsets, so the wiring the board saved stays. Under **Options**, **Erase the whole board first** forgets it, and **Use firmware files from this computer** takes three files you pick. The page needs its `firmware/` folder: opened as a file it can't read it, so serve the folder (`python3 -m http.server`, then `http://localhost:8000`) or pick the files. **By hand, with esptool** lists the files (`bootloader.bin` at 0x1000 on ESP32 or 0x0 on S3/C3, `partition-table.bin` at 0x8000, the firmware at 0x10000; the settings live in the `nvs` partition at 0x9000), the `esptool.py write_flash @flash_args` command and how to build it with ESP-IDF.
3. **Wiring** (the flight controller): which GPIO each ESC, servo and sensor is on, the Pi's link and the battery's voltage. **Send wiring** saves it on the board and restarts it. The program itself comes from the FC lab, through the Pi.
4. **Check:** **Connect** asks the board which firmware it runs and compares it with the page's. **Messages and settings** has what the board says, twice a second what it's doing (state, attitude, loop time, gyro, barometer), and a line to type settings into (`show`, `status`, `baud=921600`, `save`, `reboot`). The speed is 921600 for the flight controller (115200 for one set up before firmware v3).

Ready firmware is built separately for all three chips. S3 has 8 total motor/servo PWM outputs, C3 has 6; ESP32 has 16. C3 defaults to a 250 Hz flight loop on its single core; ESP32/S3 default to 1 kHz. These are build/default settings, not measured flight-performance guarantees. An S3 or C3 takes the firmware and its wiring over its own USB port or a USB-to-UART adapter, whichever is connected; programs go through the Pi. See [board support and wiring](docs/boards.md).

**A Raspberry Pi**'s guide has the commands to copy, each marked with where it's typed: on the Pi, or on your computer. The page remembers the Pi's `user@address` and the step you were on.
1. **Wires** to the flight controller: the pins the design gives the link, or a USB serial cable.
2. **Log in** over SSH.
3. **Prepare**, once: its serial port on, the login console and Bluetooth off it, then a restart.
4. **Software**, one of two ways: `tools/deploy_pi.sh`, which builds `dfb_pi` on your computer with zig, copies it and sets up the Pi's LiftLab folder `~/liftlab`; or the source copied over (`scp` or `git clone`) and built there.
5. **Camera**, only for a design with a flow camera on the Pi: `drone.dnc`, where the camera sits, inside one block to paste (base64, checked with its SHA-256).
6. **Start** it as a program that also starts at power-up (its commands come over UDP port 14560).
7. **Check** it in the Pi's `liftlab` control panel, over SSH: its programs, their health and the Pi's (power, temperature, Wi-Fi), and starting, stopping and restarting them ([docs/pi-suite.md](docs/pi-suite.md)).

**`firmware/`** is built by `tools/build_firmware.sh` (ESP-IDF 5.x: `. $IDF_PATH/export.sh` first) for ESP32, S3 and C3 from `runner/fc/esp32` (the flight controller) and `runner/link/esp32` (an ESP32 as a link's radio), keeping build directories and sdkconfig outside the checkout. Flash offsets come from ESP-IDF’s generated flash metadata; `firmware/manifest.json` says from which commit and with which ESP-IDF, and each file's size and SHA-256, which the page checks before writing. Rebuild it after changing the firmware's C.

### The Pi's program: `runner/pi/dfb_pi.c`

The companion beside the ESP32's runtime ([docs/fc-runtime.md](docs/fc-runtime.md)). Like the ESP32 it knows nothing about flying: it is the plumbing between the drone and the FC lab.
- **The link** to the ESP32 (`/dev/serial0` at 921600 baud by default; `--link`, `--baud`): the runtime's telemetry, logs and traces in; the IDE's programs, knobs and commands out, through the FC lab's port (UDP 14562, `--lab-port`; `runner/ground/wifi_bridge.py`'s `/lab`).
- **The Pi's own program** (`pi`, `pi_rt.h`): loaded from the IDE, run at its own rate with this Pi's sensors; its outputs are the flight controller's knobs.
- **The downward camera's flow** (`dfb_flow`'s readings to the command port, `flow_in.c`; the camera's mount from the design's `drone.dnc`, `--nav`) and **a rangefinder** on this Pi's I²C (`--range tof250:/dev/i2c-1:0x52`): to the Pi's program, and to the ESP32's as it asks (`RN_LINK_RT_FLOW`).
- **Text commands** on UDP port 14560 (`--port`) and its input: `status` (the ESP32's runtime, the Pi's program, the camera, the rangefinder, the power monitor), `power`, `height`, `flow`, `flowcal`, `esp32 LINE` (a settings line to the ESP32), `readout`, and the design's files from LiftLab (`file`/`fd`/`fget`, `wiring`, `restart`).

It also keeps flight logs in its memory, which LiftLab downloads as a zip (tables, pictures and an MCAP for Foxglove or PlotJuggler) and replays ([docs/flight-log.md](docs/flight-log.md)).

Build and run it on the Pi: `sh runner/pi/build.sh`, then `./runner/pi/dfb_pi --nav drone.dnc` (or `sh tools/deploy_pi.sh pi@HOST` from a computer). `runner/pi/test_rt_lab.c` tests it end to end behind a pseudo-terminal: a fake ESP32 running the runtime, the IDE's side on the lab port (a program up and running, its logs and traces, the Pi's program, the camera's readings, panic, link loss).

### The ESP32 by hand

From the Pi, `liftlab send flight esp32 LINE` passes a settings line to the ESP32 (`show`, `version`, `scan`, `power`, `motors=25,26,27,14`, `save`, `reboot`) and its answer comes in the log (`liftlab logs flight`); the installer's **Check → Messages and settings** does the same over USB. Flashing the merged image at offset 0 erases the saved wiring: send it again afterwards.

## Helicopter

**Helicopter (main rotor + tail rotor)** under Start from:
- **Main rotor:** a 0.6 m collective-pitch rotor on a two-servo head that tilts it fore–aft and sideways. This stands in for a swashplate's cyclic: tilting the lift off-centre is what rolls and pitches the body.
- **Tail rotor:** out on a 45 cm boom, pushing sideways.
- **Counter-torque:** the main rotor's drag twists the body the opposite way to its spin, and the tail rotor pushes against that.
- **Hover:** the tail rotor's sideways push makes it hang a few degrees to one side, as real helicopters do.

With a single rotor and nothing to counter its torque, the body spins the opposite way to the rotor.

## Airflow (physics only)

Motor cards now have **Physical model** settings for fixed KV/resistance/inertia, brushed motors and measured static prop data. Battery capacity/cell edits scale flagged battery masses unless their weight is manual. **Flight physics** shows battery amps/power, disk loading, RPM/tip Mach and timing; bounded inflow/torque coupling and optional rotor-overlap/GPS/barometer refinements extend the generic models. See [profiles and limitations](docs/simulation-physics.md) and [measured performance](docs/simulation-performance.md). Playback can slow under its frame CPU budget while the fixed physics timestep stays unchanged.

The simulation has effects the controller is never told about:

- **Rotor wakes** (`wakeVelocity`): momentum-theory downwash that speeds up and contracts below each disc. Wind and forward flight blow the wake sideways as it travels down, so the rear rotors fly into the front rotors' wash. A rotor in another's wake loses thrust.
- **Rotor aerodynamics** (`rotorAero`):
  - Glauert inflow: climbing and wake inflow cost thrust, and forward flight gains a little (translational lift);
  - ground effect, from the Cheeseman–Bennett formula;
  - rotor drag, which grows with thrust and airspeed;
  - vortex ring state: descending straight down at around the rotor's own induced velocity costs it up to 30% of its thrust.
- **Downwash on parts** (`wakeLoad`): rotor wash pushes the hub, rigid masses and cable payloads.
- **Shapes in the air** (`wingAero`, `bluffDrag`): see Wings and blunt parts, below.
- **Battery** (its type's code, `defaults/types/power/lipo.json`): a 4-cell 1.3 Ah LiPo. It supplies the current the motors really draw, drains with it and sags under it, so the same throttle gives less thrust over a flight and during hard manoeuvres. Its resting voltage follows a real discharge curve: 4.2 V per cell full, flat around 3.8 V through the middle, 3.6 V at 10%, 3.2 V empty, and collapsing past that; near empty its internal resistance grows too, so it sags more. The flight controller's voltage compensation keeps the thrust up by raising the throttles until they run out; after that the drone can no longer hold its height.
- **ESC low-voltage cutoff** (in the brushless motor's code; the battery's settings, 2.8 V per cell by default, 0 turns it off): once the pack stays under it, under load, for 1.5 s, the ESCs stop their motors; they restart only after the throttle has been at zero. **Charge at take-off** starts a flight on a part-used pack, to try this without waiting.

  On the quad from 25%, with no supervisor: it flies on as the throttles creep up (0.63 to 0.80), and at about 3% left, 3 m up, the ESCs cut out and it falls. With the supervisor (and a voltage sensor), it heads home at 20% and lands with about 18% left.

Prop radius is a motor setting. **Airflow** on the 3D view shows the wake columns.

### Wings and blunt parts

Every solid part has a shape in the air, **prism** or **wing**: the frame (Frame shape, under the frame's mass) and each rigid mass ("In the air" on its card). **+ Wing** adds a rigid mass that is a wing: 70 cm span, 10 cm chord, 6° of incidence.

- **Prism** (`bluffDrag`): drag on the face the part shows the air, by direction (Cd 1.05 on each face of its box; a sphere's or cylinder's own frontal area). A flat battery drags more face-on than edge-on. The frame as a prism keeps its general drag (`bodyDrag`).
- **Wing** (`wingAero`): a box with its chord along X (leading edge forward), span along Y and thickness along Z, tipped by its **incidence** (leading edge up). It meets the wind, its own motion and the rotors' wash: lift across the airflow rising with the angle of attack (2πα, less for a short wing), a stall at about 15° falling off to what a flat plate gives, drag that grows with the lift, acting at the quarter chord (the middle once stalled). Air from below, from behind or along the span all give sensible forces, so it works in a hover, in a side wind or flying backwards. On a servo set by you, a wing is a flap, a tilting wing or an air brake.
- **The body as a wing:** Frame shape → Wing turns the hub into one, with its own span, chord, thickness and incidence.

**The flight computers aren't told about wings.** To them a wing is an oddly shaped body, as it would be bolted onto a real drone running this firmware: the attitude and position integrators take up what it does, as they do an unknown mass. So it shows: on the **Quad with a wing** layout (an 80 × 10 cm wing at 15° over a quad), accelerating forward at sport speed it leans 20–25° and the wing pushes *down*; cruising at 6.5 m/s it leans about 10° and the wing lifts about 1 N (11% of the weight), and the drone balloons up 20–30 cm before the integrators take it back. With the frame as a 70 cm wing, a quad only reaches about 3.5 m/s at sport: the plate drags when it leans. Each wing is drawn as one: a cambered airfoil (2% camber, its thickness from the wing's) stretched along its span. **Wing lift** and **Wing drag** (Settings → View → Forces, each its own switch, in the legend) draw each wing's lift (green, across the air past it) and drag (orange, along it) from where they act, smoothed over a tenth of a second and sized like the thrust arrows; under the torque line, the readout gives the wings' lift (and whether it pulls up or down), their drag, the angle of attack and the airspeed of the biggest wing, and says when it has stalled. A chip under the airframe check gives the wings' pull with its share of the weight.

### Imperfect air and parts

Real drones never hover perfectly still, even with a good controller. The simulator adds what disturbs them (Target & environment panel):
- **Turbulence** (0 still air, 1 gusty; default 0.3, light). Gusts ride on the steady wind, random and lasting about 2 s, stronger in stronger wind and weaker vertically. They push the drone around and change what each rotor meets.
- **Churned air at each rotor.** Each disc meets small eddies of its own, lasting about a tenth of a second, from the turbulence and from its own wash curling back. The eddies are about three times stronger near the ground or a roof. Each rotor's thrust wobbles by a few percent on its own, and that uneven push is what makes a real hover twitch. Even still air keeps a little of it.
- **Motor and prop differences** (1 typical; 0 identical). No two motors and props are alike: each one's thrust differs from its card by about 3%, its drag by about 5% and its spin-up time by about 10%. Each motor's values stay fixed for that motor. The program isn't told; its integrators have to absorb it.

## Servo joints and rods

A **servo joint** is a hinge mounted on the frame, on a rod or on another joint. A **rod / lever** is a rigid stick with a mass; whatever you attach to it rides at its far end. Anything can be attached to either: motors, rigid masses, cable payloads, sensors, rods and further joints. Chaining them builds an arm: shoulder servo → upper-arm rod → elbow servo → forearm rod → hand and camera. **+ Motor on servo** adds a joint with a motor at the same point, the usual tilt-rotor.

**Its motor** is any type for a joint: a hobby or a continuous servo, a gear motor on an H-bridge (with an encoder or without), a Feetech or Dynamixel bus servo, a Damiao or RobStride CAN motor, or [one of your own](docs/types.md#motors). Its card has the type, its model, what it is told (an angle, a speed, a torque) and what it does when the program stops. The program moves it, and hears from it what it says: its angle, its speed, its torque.

**Wheels** (**+ Add → Wheels**): a driven one with its motor, a free one, a caster. A wheel on a joint that turns without end drives the robot; anywhere else it rolls freely. Its card has its type (a tyre, a swivel or a ball caster, an omni or a mecanum wheel, or [one of your own](docs/types.md#wheels)), its size, its grip along and across, its rolling resistance and its weight. The library (**Computers → Library… → Wheels**) has them all.

**A robot without a propeller** drives, or stands and moves its joints. Its program starts as LiftLab's [driving program](docs/drive-program.md) if it has driven wheels: W and S, A and D (or the arrows) drive and turn it. The page then has what such a robot has: no Take off or height, but its speed, its heading and the steepest slope it climbs.

**Material** ([more](docs/types.md#materials)): the frame, its arms, a rod or a solid part can have one: carbon plate or tube, a PLA or PETG print, moulded ABS, aluminium, wood, foam, or one of your own (**Computers → Library… → Materials**). A mass you set stays; **Mass from its material** lets it follow from the size. Material and shape (a tube, a bar) also say how arms and rods bend and ring while **Vibration through the structure** is on, and an IMU can then sit on soft pads.

**Adding a part asks where it goes.** Each **+** button opens the airframe as a tree (the frame, then each servo, rod and latch, indented the way the parts list indents them). Pick **on Frame**, or **on** a servo, rod or latch, and the part is attached there. A servo, a rod or a latch can also go **between** a part and what it hangs on: with a rod on the frame and a motor on the rod, *between Rod 1 and M1* puts a latch in there, the motor hanging from it. Nothing moves: the latch's hook goes at the motor's top, a servo's pivot at the part, a rod from where the part hung to the part, and the part keeps its place. Esc closes the list.

**The parts list is the attachment tree.** The frame is at the top. Each servo or rod shows what it carries, indented beneath it with guide lines, and can be folded away. You attach things by dragging:
- **Onto a servo or rod:** drag a part by its grip (⠿) onto it to attach it there.
- **Onto Frame:** to take a part off.
- **Without dragging:** each card's **Attached to** field does the same.

Placement follows what you drop onto:
- A part put on a rod goes to the rod's far end.
- A motor or rod put on a servo goes onto the servo's pivot (a tilt-rotor, an arm); anything else goes just below it.
- A servo given its first motor is one the program steers.
- **The rule is the same for every part:** moving or turning a part (typed values, sliders or edit-mode handles) carries everything attached to it, and everything attached to that, and so on; what it is attached to stays put. With A carrying B carrying C: move or turn A and B and C follow; move or turn B and C follows while A stays. Turns are rigid, so what's on a part keeps its angles to it. Lengthening a rod moves what's at its end.
- A rod can also be **rolled about its length** (its card, or its ring along the rod), which turns what's on it round the rod.

**How a servo is mounted.** You describe a servo by which way it swings what it carries. What it carries sticks out from it one way: toward the parts, or along a rotor's thrust when the rotor sits on the pivot. The servo swings that load toward a chosen direction and back; the hinge axis follows from the two.
- **In edit mode:** select a servo and the view centres on it and plays its swing, moving everything on it (a rotor's thrust arrow shows where the thrust points). Like a motor or a rod, it has three rotation rings (red, green, blue): drag one to turn the servo about that axis, and everything attached to it turns with it about its pivot. Drag either dot at the ends of the fan to change the travel. The edit bar's servo panel has three rows: **Swings** (quick picks that change the swing direction while leaving the load where it is: forward–back, left–right, up–down, along the rod; the exact angle; ⟲ ⟳ to turn it 15°), **Travel** (− / +), and **Preview** (play/pause, hold at either limit, or a slider to hold any angle).
- **On its card**, grouped as Pivot, Swing, Control and Servo hardware: **Swings** (the same quick picks), **Swing direction** in degrees, and **Hinge lean**, which tilts the hinge so the load sweeps a cone instead of a flat arc.
- **What "relative" means:** the angle is measured from the mount's own X (its Z when X runs along the load). On the frame or on another servo's output that's the body axes; on a rod, X runs along the rod and Z is as near to up as the rod allows. Turning the rod keeps the servo at the same angle to it, and swings everything it carries along.

**Seeing the travel.** In edit mode each servo shows what it can sweep:
- **The fan:** an amber sector in its plane of motion (amber is used for servo travel everywhere, so it doesn't mix with the rotors' blue), out to the farthest part it carries (a rotor's rim), between its limits either side of 0°. The 0° line is dashed; it is where the parts sit as placed.
- **The paths:** each carried part's path as a dashed arc.
- **The hinge axis:** a dashed line through the pivot, and the servo's case and horn are drawn on it.

The servo you've selected is drawn brighter, as is any servo carrying the part you've selected. In flight, with Forces on, a servo steering a rotor keeps a faint fan so you can see the rotor tip across it.

A rod points by presets (down, forward, back, left, right, up) or by exact angles, and its rings swing it with everything it carries.

- **Positions and mounts** are entered with every joint at 0°, in body axes. The joints above a part carry it from there (`jointRotation`), nearest first.
- **The motor's own settings.** A hobby servo's: range, no-load speed, and its own mass, plus the traits the program isn't told: stall torque, command delay, trim error, and whether it reports its angle. The others have their type's.

What moving parts do in the physics:
- **Full coupled dynamics.** Each joint's output is its own rigid body, solved together with the frame (see What it models). Swinging an arm moves and turns the frame the other way, the servo has to fight gravity, thrust and the frame's own motion, and nothing is approximated as quasi-static.
- **Rotors, cables, contacts.** Rotors, wakes, cable attachments and ground contact points all move with their joints.
- **Sensors.** A sensor on a joint moves and turns with it. Its gyro also feels the joint turning, its accelerometer feels the arm's own acceleration, and a camera or GPS antenna on it also feels the joint's motion.

A joint carrying a motor is an output of the program's mixer (a tilt-rotor, a swashplate). Any other is **Set by me**: a live angle you change in flight, which is how you'd swing a robot hand.

## Cargo: dropping things and picking them up

A **latch** is a part like any other (Attach → **Latch (drop, grab)**): a hook, a gripper or an electromagnet, mounted on the frame, a rod or a servo. Anything can hang from it: a parcel, a cable payload, a whole arm, a motor, the battery. Add a part on it (or **between** a part and what it hangs on) and it hangs from the hook, its top at the hook. Drag a part that's already there onto it in the list (or set its **Attached to**) and it hangs from it where it is: nothing moves.

**Letting go.** Opened in flight, a latch takes its open/close time (0.15 s by default); half open, everything under it falls away together as one loose body, keeping the drone's speed and spin at that moment. A cable payload falls as a ball of its own, from where it was swinging. The drone is lighter at once, and its program isn't told.

**Picking up.** Opened again, a latch shows how far the nearest loose thing is: a dashed line from its hook to that thing's grab point (the middle of its top), green within the latch's **reach**, grey further away, and the same distance on its button. Close it with something within reach and that thing snaps under the hook, in the drone's axes, and the drone carries it from then on (the two share their momentum). Closed with nothing in reach, it just closes. Loose things include whatever the drone dropped and the **things to pick up** set in the Cargo section of the right panel (its Flight tab): boxes with a name, a mass, a size and a place (from the start point), resting on whatever is under them. They're on the map only when the airframe has a latch.

**The buttons.** Each latch has a button on the view, above the flight controls: *drop 250 g* when it holds something, *grab · 12 cm* when something is within reach. **G** works the chosen one (the last one pressed).

**Power.** The drone runs on a battery: **Computers → Architecture → + Add → Battery**, or a rigid mass marked "It's a battery" on its card (the layouts' Battery is one, and so is a mass named Battery in a design saved before this). A battery powers the drone while it's on board and connected to the power distribution (**Computers → Power**: a row per battery, connected unless you disconnect it; its settings also have the voltage-sense wiring and the pack's part on the airframe). With no battery connected (none on the airframe, all disconnected, or the last one dropped from a latch) the drone has no power: the motors stop, every board goes dark (its latches stay where they are) and the command module raises its "no telemetry" alarm, until the next reset. The status says which of those it is.

**What's solid.** A loose thing falls under gravity and air drag and bounces to rest on the ground, roofs and other things already at rest, through contact springs at its corners. Once at rest it is solid to the drone: it can stand on it, and its spinning props break on it like on anything else. It doesn't push a resting thing about, and a falling one passes through the drone.

**The Cargo quad** (Layouts) has a hook beside the battery carrying a 250 g bag on a 35 cm line; a 250 g parcel waits 1.3 m away. Drop the bag, fly over the parcel, come down slowly and grab it.

Latches work in the simulator only: the firmware drives none.

## AI agent

The **AI** tab (left panel) connects an AI model that can do what you do here: read the state, fly, rebuild the airframe, change the wiring, write the program, change the wind, break parts, and run the simulation to see what happened. It works on the simulator only: the page has no link to a real drone.

**Connecting.** Until a model is connected the tab is one card: pick the provider (OpenAI, OpenRouter, Ollama or LM Studio on this computer, or another OpenAI-compatible API), the base URL, the API key and the model (**Load models** lists what the endpoint has), and **Connect** (it checks the connection first; a server that doesn't list its models can be saved anyway). Use a model that can call tools. The page sends requests straight from your browser to that endpoint; the key goes nowhere else. It's kept until the tab closes, or in this browser if you tick **Remember**. A server on this computer must allow requests from a web page (CORS; for Ollama, start it with `OLLAMA_ORIGINS=*`). **⚙ Settings** shows the connection, to change or remove (your chats and triggers stay).

**Threads.** Once connected, the tab is the chat. Its list has your **chats** (**+ New chat**; each titled by its first message, with the tokens it used) and the **triggers**, each with its own thread. A thread's header shows the model and the tokens and requests it used; the list's header, the session's against its budget. Chats are kept in this browser (the newest 30, and each trigger's).

**The chat.** Ask in words: "fly a 2 m square at 2 m height and say how well it held the corners", "add a wing and see how it flies in 5 m/s wind", "find out why it crashes when M2 stops". Each tool it uses shows as a line you can open to see what it sent and got back. Its tools:

- **Reading:** the state (position, attitude, target, battery, wind, the airframe check, latches, recent events), the last 120 s of telemetry (10 samples a second), the airframe and any part, the computers, the program and its code.
- **Building:** add a part (on the frame, on a servo, rod or latch, or between a part and what it hangs on, as the + buttons do), change a part's fields, attach, remove, set the frame mass and the battery, load a layout, set the boards and their wiring.
- **Program:** change the design's program; it compiles and tests itself first, and an error goes back to the model with nothing changed.
- **Flying and the map:** reset, pause, run, speed; the program's knobs; fly to a point, hold, home; open or close a latch; wind, turbulence, light, map; break a motor, servo or the battery, repair all.
- **Waiting:** run the simulation for a number of seconds, in real time or as fast as it goes, optionally until a condition holds (`err < 0.1`), and report the range of height, distance to target and tilt, and what happened.

**Everything else.** It reaches what the page shows or does: every part's true state, each motor's thrust, throttle, speed and current, each sensor's reading, the program's state and log, the airframe check in full, the links' settings; it holds the flight keys and pokes, sets the camera and what the view draws, saves and opens designs, and undoes.

**Undoing it.** Airframe and computer changes go into Undo like your own. Settings can make it ask before every program change (Apply / Don't, in the chat).

**While it thinks** the simulation pauses (it picks up where it was when the answer comes); untick it in Settings to keep it running. A turn goes on until it's done; after 40 requests in one turn (Settings) it stops with a **Continue** button, in case it's going round in circles, and Continue picks the same turn up where it stopped. Every request also counts against the session's budget (200 by default, in Settings, with the tokens used so far); reaching it offers to allow as many again and carry on, so a loop can't run away with your API credit.

**Triggers** (**+ New trigger** in the list; its settings at the top of its thread, what happened below, where you can carry on the conversation) ask the AI on their own when something happens: it crashes, the battery falls below a level, it tilts more than an angle, the program stops, every N seconds while flying, or an expression of your own over the telemetry (`alt < 0.5 && flying`, `err > 1 && batt < 40`). They're checked 10 times a simulated second; one fires when its condition turns true, with its message and the state at that moment, and not again within its gap. **Keep flying** lets the simulation run while the AI thinks about it, as a real drone would have to, instead of pausing.

## Saved drones, undo and redo

A saved drone is the whole design: the airframe, its flight computers and their program. In the **Drone gallery**:
- **Names:** click a name to type another, on the map or in *My drones*. A name that's taken gets a number. Rename a saved one and the drone on the map that goes by its name follows.
- **Save** keeps a drone as it is now, its name too: the first time as a new one, then in the same one. It says **Saved** when there is nothing to save. **Save as…** keeps it as a new one under another name, never over one you have; the drone on the map is the new one from then on. A dot on the Drone gallery button says a drone on the map has changes that aren't saved (its tooltip says which), and that drone's Save has one too. Wind and air are the map's: they aren't changes to a drone.
- **Share** makes a compressed link after `#`: it holds the whole design and sends it to no server.
- **⋯** has Rename and **Export to a file** (JSON, `"format": "drone-force-bench-design"`, for the repository or another machine), and for a saved one **Put in place of** the selected drone, **Undo changes since saved** and **Delete** (the ones on the map stay). You're asked to save first when something replaces a drone with changes.
- **Import…** takes a shared link, its code or a file into *My drones*.
- **Where they're kept:** as a published artifact, in your account, private to you and there on any device. Else in this browser: **Back up…** saves everything LiftLab keeps in it (drones, maps and programs) to a file, and restores it.

- **Undo and Redo** (floating at the bottom of the sidebar on Airframe and Computers, and in the edit bar, or Ctrl+Z / ⌘Z and Ctrl+Shift+Z / ⌘⇧Z / Ctrl+Y) step through every change to the airframe: moving, rotating, adding and removing parts, attaching them, editing their cards, loading a layout or opening a design. A continuous drag of a handle or slider is one step. Up to 300 steps.

A design is the airframe (frame and every part), its flight computers and wiring, its links and its program. Flight state isn't part of it.

## Editing the airframe

- **Type numbers:** every value on the Airframe tab has a box you can type into. Typed values can go beyond the slider's range, for example positions up to ±2 m.
- **Edit mode:** press **Edit** on the 3D view (or **E**). The simulation pauses and the airframe is drawn level in its own body axes. Hover to see a part's name, click to select it (or click its card), then drag:
  - **arrows** to move along X (red), Y (green) or Z (blue);
  - **squares** to move within a plane;
  - **rings** to rotate: a motor's shaft, a servo (with everything on it), a rod (with everything on it), or an IMU's or compass's mount.
- **What you can pick:** only the solid part under the pointer (arrows, arcs, fans and hidden shapes don't count, and the frame hides what's behind it). Clicking the arm a part hangs on picks that part. The hover label for a motor says whether it pulls or pushes and which way it spins, and in edit mode every motor shows a small thrust arrow (the selected one's is bold and drawn on top), so pushers stand out.
- **Snapping and exiting:** positions snap to 5 mm and angles to 5°; hold **Shift** for 1 mm and 1°. **Esc** deselects, then leaves edit mode. **Done** or **Run** resumes the simulation.
- **Live feedback:** the airframe check, mass properties and the part's card update as you drag.

## Views

**Settings → View** (top right of the 3D view) has a switch for everything drawn over the scene, grouped:
- **Forces:** thrust, weight, wind.
- **Torque:** rotor torque, net torque. All off by default; **Q** turns rotor and net torque on and off together.
- **Airframe:** prop spin, servo range, centre of mass, sensor beams, airflow.
- **Flight:** trail, target; the onboard camera and the ground map over the view.
- **Scene:** ground grid, readouts, legend.

**Frame.** The first card in Airframe's parts is the frame: a box (a hub, or a plate the parts are fixed to) with its size X/Y/Z and mass, or a wing; its centre of mass and attachment points. Its size sets its inertia, the corners it rests on, its collisions and the air's push on it. Click the frame in Edit to open it.

**Onboard camera.** Any rigid mass can carry a camera: in its part card, **It carries a camera** sets its lens (normal, or a fisheye: equidistant, equisolid or stereographic, up to 240° across with black past the lens circle), field of view, picture size, frame rate and where it looks (along the part's forward axis, tilted up or down and panned). The selected drone's camera picture is the **Camera** card in the Ground tab, at the camera's own resolution and frame rate in simulated time, without the force arrows and markers. **⇄** steps through the drone's cameras. Settings → Onboard camera puts it over the view, or drag it there.

**Cards over the view.** A pin keeps a card at the top of its tab. Any card with a pin can also be dragged by its name onto the 3D view, and stays there whatever tab is open: move it by its name, size it from its edges and corners. Its pin puts it back in its tab, and so does dragging it off the view. On a touch screen, press a card's name for a moment first. With the keys: Alt+Shift+an arrow on its pin puts it over the view and moves it. Lens distortion, exposure, motion blur, compression and the video link's delay are not simulated.

Presets switch everything back to the defaults, everything on, or just the drone. The button counts how many switches differ from the defaults, the legend lists only what's shown, and your choice is kept in this browser.

The box under the view buttons (top right of the 3D view) sets how you look at the drone, in flight and while editing:
- **Orientation triad:** the drone's X (forward), Y (left) and Z (up) as the camera sees them. Click an axis end to look from that side: the filled ends are front, left and top, the hollow ones back, right and bottom.
- **Persp / Ortho:** perspective, or orthographic (no foreshortening, so parts line up and lengths compare directly). Zoom works the same in both.
- **Top, Front, Side, Iso** buttons. The camera glides there in a quarter second.
- **Keys:** numpad 1, 3, 7 for front, right, top (with Ctrl: back, left, bottom), numpad 0 for iso, **O** or numpad 5 for perspective/orthographic, and **V** steps through top, front, right and iso on a keyboard without a numpad.

Named views are relative to the drone: in flight "front" means facing its nose wherever it's heading (and turns Chase off); while editing, body axes. Selecting a part while editing centres the view on it. You can orbit all the way over the top and underneath.

### Torque

Off by default: turn it on in **Settings → View** (or with **Q**). It draws the torques on the drone in pink, as turning arrows. An arc goes round the torque's axis the way it turns (right-hand rule: thumb along the axis, fingers the way it turns), and sweeps further the bigger the torque:
- **At each rotor:** its reaction torque, the motor pushing the frame back the opposite way to the prop's spin. The thrust arrows don't show this, and it is what makes a quad yaw: the rotors spinning one way against the ones spinning the other.
- **At the centre of mass:** the **net torque**, everything that turns the drone together: thrust lever arms, rotor reactions, gyroscopic torques, air drag, cables and the ground. Weight adds none there. It is drawn as an arc with an axis arrow, seen through the airframe, and smoothed over 0.15 s (the rotor arcs over 0.1 s). It equals J·ω̇ + ω × Jω, so it is exactly what changes the drone's spin.
The readout under the speed line gives the net torque in body axes: roll about X (forward), pitch about Y (left), yaw about Z (up), in N·m. In a steady hover it hovers around zero.

## Sensors

The program doesn't see the true state, only what the sensors report. Sensors are parts you attach on the Airframe tab, each with a position and mount angle you can set:

| Sensor | Imperfections |
|---|---|
| IMU (gyro + accelerometer) | Noise, turn-on bias, gyro bias drift, range limits, sample rate, delay. Motor vibration (a sinusoid per motor at its rotation frequency) is stronger near busy motors, and a slow sample rate aliases it; with [Vibration through the structure](docs/simulation-physics.md#vibration-through-the-structure) on, it comes through arms and mounts that ring. An off-center accelerometer also feels the drone's rotation. |
| Compass | Noise, hard-iron offset, and interference from motor currents that grows with throttle and falls off with distance. |
| Barometer | Noise and slow drift. |
| Position fix | GPS, RTK GPS or motion-capture presets: noise, a slowly wandering error, update rate, delay, and a "signal lost" switch. |
| Optical flow + rangefinder | A downward camera that tracks how the ground slides past, plus a distance sensor. Flow noise grows as tracking quality drops; each axis has its own scale error; it saturates above a maximum flow rate. Quality depends on the ground's texture, the light and the height. The rangefinder has minimum and maximum range and noise that grows with distance. |

Every sensor has a mass, editable on its card (defaults: IMU 3 g, compass 2 g, barometer 2 g, GPS 15 g, optical flow 5 g). It counts toward the weight, the centre of mass and the inertia, rides on whatever it is attached to, and touches the ground. Designs saved before sensors had a mass get these defaults when opened.

Each sensor can be marked as known or unknown: an unknown one is taken to sit at the hub with no rotation, which is how you model a misplaced or misaligned sensor.

### Optical flow

The camera sees the ground slide by at flow ≈ ω − v/d: rotation makes the image move even when the drone doesn't, and the same speed gives less flow from higher up. The program takes the rotation out with the gyro and multiplies by the rangefinder's distance to get the speed over the ground.

- The **Toy-drone rebuild (1S, ESP32 + Pi Zero, video board)** layout is a folding 1S toy airframe (from an AirVolt A13) with an ESP32 flight controller and a Pi Zero on a perfboard, a GY-87 (IMU, compass, barometer), the toy's brushless motors (fixed brushless physical models, about 0.9 N each at 3.8 V), a 1S 1800 mAh pack, its arm ESCs (the flight board's ESC configuration: 490 Hz, a 550 µs stop pulse, 1070–1940 µs) and its two-camera Wi-Fi video board (front and down cameras, 640×352). Masses, positions, prop size and motor constants are estimates from photos and listings: weigh and measure the real parts and edit them. With no position sensor it holds height on the barometer and drifts slowly sideways; add an optical-flow sensor or a position fix to hold position.
- The **Indoor quad (optical flow, no GPS)** preset is a quad with an IMU, compass, barometer and a flow sensor, and no position fix.
- **Target & environment** has *Ground texture* and *Light* sliders. Over water, in the dark, or above the rangefinder's range, flow drops out and the drone drifts slowly on the accelerometer and drag alone.
- The sensor looks along its own −Z. A flow sensor that is rotated but marked unknown to the controller reads velocity in the wrong direction, and the drone flies away, which is what happens on a real drone with a mis-set sensor orientation.
Sensor noise comes from seeds, so every reset replays the same noise. Each sensor gets its own noise, worked out from the noise seed, its kind, its place among sensors of that kind, and the sample number. Adding a sensor, or a reading that doesn't happen (out of range, no fix), leaves the other sensors' noise unchanged. Swapping a part for another of the same kind keeps its noise. See [Seeds](#seeds).

## Heat and failures

Every motor, servo and the battery has a temperature and a health, and each can fail.

### Heat (`thermalModel`)

Each part is one lump of heat: C dT/dt = P − G (T − T_air). The air temperature is a slider on the Airframe tab.

| Part | Heat in (P) | Holds (C) and loses (G) | What heat does |
|---|---|---|---|
| Motor | i² R: its copper loss, with R rising 0.39%/K; its back-EMF constant falls 0.12%/K, so a hot motor needs more current for the same thrust | C from the motor's mass. G is set so full load settles 25% past the limit with Cooling = 1, and grows with speed (its own prop cools it) | Past its limit it loses thrust for good, faster the hotter it is. 35 K past the limit it fails the way you set: stops, or loses the thrust percentage you gave it |
| Battery | I² R_int, with R_int higher when cold and when worn | From the pack's mass (38 g per Ah per cell) | Past its limit it wears (less capacity, more resistance). 25 K past it, it loses a cell or cuts out |

Motor cards have **Temperature limit**, **Cooling**, **Overheating damages it** and **When it fails**. The battery's are in **Computers → Power**: cells, capacity, internal resistance, limit, sensors and failure mode.

### Breaking things

The Health panel (right column) lists every part with its true temperature and state and what the drone's sensors say about it. Each row has a **Break…** menu that fails the part mid-flight:

- **Motor:** stop it, or lose its set percentage of thrust.
- **Servo:** jam it where it is, or make it go limp (friction only, no torque).
- **Battery:** lose a cell, or cut out.
- **Link:** lose the ground: no control reaches the robot, and its program does what it does then.

**Repair all** undoes every failure without resetting the flight.

### What the drone can sense

The health sensors run on their own random stream (from the noise seed), so switching them on doesn't change the flight's other noise.

| Sensor | Where it's set | Rate, delay, noise |
|---|---|---|
| Motor temperature sensor | Motor card, off by default | 10 Hz, 1.5 s thermal lag, ±0.3 °C |
| ESC telemetry (rpm and current) | Motor card, on by default | 50 Hz |
| Battery voltage and current | Battery section | 50 Hz |
| Battery temperature | Battery section | 2 Hz, 5 s lag |

## What it models

The physics isn't simplified for speed; every step (2 kHz) does the full version. The program's `tick` runs at the board's rate.

- **Articulated rigid bodies** (`js/multibody.js`, `rigidBody`). The frame is a free-floating body and every servo joint adds another: the servo's output and everything rigidly on it, including rods, further joints and what they carry. The equations of motion for the frame's 6 degrees of freedom plus every joint angle are built each step with the recursive Newton–Euler algorithm (Featherstone) and solved together. So a swinging arm pushes the frame the other way, a load drags its servo, the whole thing conserves momentum in free fall (checked: angular momentum to 0.2%, linear to 0.01% while an arm swings ±60°), and a sensor on an arm feels the arm's own acceleration.
- **Motors** (`motorDynamics`). Each motor uses a generic brushless motor/ESC/prop model sized from its card. Selecting the brushed MOSFET output profile changes the hardware signal and applies its duty ceiling in simulation; it does not select a separate brushed-motor physics model. In the current model, throttle sets the voltage, back-EMF and winding resistance set the current, current sets the torque, the prop's inertia sets how fast it spins up, and thrust and drag torque grow with speed squared. From that come a throttle curve that bends upward, spin-up faster than spin-down, a current-limited start from standstill, thrust that fades with the battery, the frame feeling each motor's torque while it speeds up (the spin-up reaction), and the gyroscopic torque of a spinning prop when the frame or its servo turns it. Health scales the thrust. Hover hints (rpm and amps) show on each motor's bar. The prop is sized by momentum theory from its card: its rated thrust and diameter set how fast it spins at full throttle (thrust = Ct·ρ·n²·D⁴, Ct = 0.10, a typical multirotor prop), and its figure of merit sets the power it takes (the ideal power to push the air down, T^1.5/√(2ρA), over the figure of merit). That fixes its drag torque ratio κ = √Ct·D/(2π·FM·√(π/2)): about 0.011 m for a 7″ prop at 0.6. κ is also the yaw the props make, so the controller's description and the airframe check use the same value. The motor card shows it, with the full-thrust rpm and the air power at half thrust. A bigger prop spins slower and draws less current for the same thrust; a better prop (higher figure of merit) less again. The Quad X layout (0.9 kg, 4S 1.3 Ah) hovers at about 8,400 rpm on 7.9 A, around 8 minutes to 20% charge.
- **Pullers and pushers** (a motor's **Prop** setting). A motor is mounted along its shaft, which points from the motor to the prop (the shaft tilt and azimuth). A puller (tractor) makes thrust along the shaft, toward the prop, and blows air back past the motor. A pusher's prop is pitched the other way: its thrust points back along the shaft, toward the motor, and it blows air away past the prop. Spin is always seen facing the prop, so the drag torque and gyroscopic torque follow the prop's real rotation either way; a pusher's spin about its thrust axis is the reverse of its card. A quad of pushers hung under the arms (shafts down) flies the same as an ordinary quad. In edit mode the selected motor shows its thrust arrow. Two faint arcs with arrowheads on each prop disc show which way it turns, seen facing the prop.
- **Collective-pitch rotors** (a motor's **Blade pitch** setting), as on a helicopter. The ESC's governor holds the rotor at a set speed and the blade pitch sets the thrust, so thrust follows the command after the pitch servo's 30 ms lag. The rotor never speeds up or slows down, so there's no spin-up twist, but more pitch means more drag torque, which twists the frame. The blades flap: the disc follows the mast a few milliseconds behind (flapping time constant 16/(γΩ), Lock number γ ≈ 4), so turning the airframe doesn't meet the rotor's gyroscopic stiffness the way a rigid prop does. With rigid blades, a helicopter-sized rotor couples the axes so strongly the controller can't hold it.
- **Servo joints** (`servoTorque`). A hobby servo is a geared motor with a position loop: full stall torque when stopped, none at its no-load speed, a 3° proportional band, the gearbox's reflected inertia, a command delay, and hard stops just past its travel. It moves by the multibody dynamics, so a light arm snaps to its target, a heavy one lags and overshoots, and thrust or weight on an arm holds it slightly off target (checked: a 100 g weight on a 15 cm arm sags it 0.5°).
- **Rigid mass:** box, sphere or vertical cylinder, riding on whichever body it's attached to; in the air a prism (drag) or, as a box, a wing (lift and drag), turned by its incidence.
- **Grip and wheels** (`gripForce`, `js/wheels.js`). Whatever touches holds where it is until it slips, up to its grip times what presses on it: the ground's, an object's and the part's own. A wheel on a joint that turns without end drives the robot, any other rolls freely, casters swing round, omni and mecanum rollers give way across their axles; what a tyre does is its type's code. [More](docs/simulation-physics.md#ground-contact-grip-and-wheels).
- **Vibration through the structure** (`js/structure.js`), off at first: arms, rods and soft mounts bend, each in several ways, as the props' imbalance and blades shake them at their real speed; the IMU's chip filters it and folds down what is too fast for it. **Record vibration** (Tuning) shows it, so a filter can be tried here first. It is one of the kinds of [extra physics](docs/simulation-physics.md#extra-physics) in **Environment**, each with its own switch and what it costs.
- **Mass on cable:** an independent point mass on a tension-only spring-damper cable that can swing, go slack, touch the ground/buildings and collide as a sphere with any drone (including its carrier). Body hits exchange momentum; spinning prop strikes damage the prop. Dropped cable masses keep interacting with drones.
- **Sensors:** each rides on its body. The IMU has scale errors and axis misalignment as well as noise, bias and drift; the magnetometer has soft-iron distortion as well as hard iron and motor interference.

## Flight envelope

The attainable set of accelerations is the sum of what each rotor can make: anything from zero to full thrust, along any direction its servos can swing it to (sampled across each servo's range). A swung rotor's sideways push costs it lift (T cos θ up, T sin θ across); an earlier straight-line version treated the two as independent and could call a layout flyable that couldn't hold its yaw. The set is compared with what hover requires, including static cable loads, and reported as Flyable / Marginal / Cannot hover / Not controllable, plus per-axis headroom.

**Lift is never traded away completely.** When a torque can't be cancelled (a big rotor off the balance point, a spin reaction nothing can counter), the allocation keeps at least 75% of the lift asked for and lets the attitude take the rest of the shortfall. Before this, the cheapest answer to such a torque was to switch the big rotor off, and the drone dropped as if that rotor made no thrust.

## Known simplifications

- Sensors have no temperature effects.
- Magnetic interference comes only from motor currents, not from wiring or the battery.
- Airflow uses engineering models (momentum theory, Glauert inflow, a skewed wake), not CFD. The prop's drag torque doesn't change with inflow.
- A wing is one panel with one angle of attack, taken at its middle (a long wing's tips don't see different air), with the rotors' wash where its middle is. Wings and blunt parts don't shade each other or the rotors, and a prop's disc can sit inside a wing without touching it. Nothing on board knows about wings: there is no airspeed sensor and no control through them.
- Structure is rigid: frames, rods and servo horns don't flex, and gears have no backlash.
- One grip holds and drags: nothing slips more easily once it slides. Tyres don't give sideways, and the wheels of an assembly that came off don't turn.
- Each part is one lump of heat: a motor's windings and its case aren't separate, and the battery's cells heat evenly.
- Cargo: released cable masses exchange impulses with drones, including waking a resting mass. Other loose rigid cargo uses corner springs and static proxies: falling parcels still pass through drones, and drones do not move resting parcels. Loose things stack only on ones already at rest. Cable lines and pairs of payload balls do not collide. Picking up snaps the thing under the hook in the drone's axes. The ESP32 flight firmware has no latch outputs yet: in the simulator any board can run the Cargo task, but on hardware only `dfb_pi --latch` drives latches so far.

## Layout

| Folder | What it holds |
|---|---|
| `index.html`, `js/`, `css/` | The page: plain scripts, no build step. Each file says at its top what it is |
| `fc-ide.html` | The FC lab |
| `defaults/` | What LiftLab ships with: layouts, programs, settings, sites. `tools/stamp_ui_assets.py` packs it into `js/defaults-data.js` |
| `runner/rn.c`, `rn_link.c` | The step runner every program runs on, and the frames between the Pi and the ESP32 |
| `runner/fc/` | The runtime (`rt_core.c`): `esp32/` is the flight controller's firmware, `build_wasm.sh` the simulator's build |
| `runner/pi/` | The drone's Pi: `dfb_pi` (the companion), `dfb_flow` (the camera), `suite/` (the `liftlab` panel) |
| `runner/link/` | The drone link: its protocol (`dlink.c`), the program at both ends (`dfb_link.c`), an ESP32 as a radio (`esp32/`) |
| `runner/ground/` | `wifi_bridge.py`: from the page to the drone, on this computer |
| `firmware/` | The firmware the page flashes, built by CI (`.github/workflows/firmware.yml`) |
| `survey/` | Room Survey |
| `tools/` | Builds, deployment and tests |

After changing JavaScript, CSS or `defaults/`, run `python3 tools/stamp_ui_assets.py`.

## Checks

`python3 tools/test.py` runs the tests a change can have touched (`--all`: every one, as CI does). The browser tests (`browser_`) need Chrome and get a minute together, no more: a new one has to fit in, or another goes.
