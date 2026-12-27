# Flight physics profiles

The simulator now supports the inexpensive and bounded models from the [impact assessment](simulation-impact.md). They improve internal consistency and component experiments; measured accuracy against real flight remains unverified.

## Design readouts

In **Edit** mode, the viewport replaces flight time, position and speed with design mass, rotor count/summed disk area, disk loading, upward static thrust-to-weight, rigid center of gravity, nominal battery energy and estimated maximum RPM/tip Mach. **Settings → Readouts** controls their visibility. Leaving Edit restores the flight HUD.

These values use the saved components at joint rest angles, including unknown masses and cable payloads in total weight. They ignore dropped cargo, simulated failures, battery depletion and live joint poses. Disk loading is weight divided by summed disk area, without correcting overlaps or rotor tilt. Thrust-to-weight sums upward thrust at rest with configured wiring/duty limits, current air density and full-pack resting voltage; it omits voltage sag and is not a hover feasibility verdict. Battery energy uses 3.7 V per LiPo cell and the configured Ah capacity. Center of gravity describes only rigid parts, in millimeters from the hub. RPM/tip Mach is a static motor estimate, not a manufacturer speed limit or efficiency target.

## Devices in code

What a motor, a battery, a supply, a converter, a latch, a sensor or a power monitor does isn't in the simulator: it is code in
the device's definition ([types.md](types.md)), and the simulator runs it, motors, sources and latches at every 0.5 ms step. The
simulator has what is around them: the shaft and what it turns, the air, the heat, the wires, the ground. The sections below
describe LiftLab's own definitions and that part.

A joint's motor turns the joint itself: its torque, its damping and its friction go into the arm's motion with the load, gravity
and the rotor thrust on it, and the arm pushes back on the drone. It is drawn at its real size, with its shaft where its type says.

## Motor and propeller

Open a motor’s **Physical model** section. Generic mode preserves the existing inferred motor: changing its thrust/prop settings also changes its inferred KV, resistance and inertia. Fixed brushless or brushed mode freezes those traits, so a prop swap changes the load on the same motor. Initial fixed values are estimates, not specifications of an identified product.

The electrical model uses `Ke = 60 / (2π KV)`, equivalent winding resistance, current limit and combined motor/prop inertia. Brushed mode adds brush voltage drop and mechanical friction. The motor's own code gives its torque and current (**Edit its type…** changes it). Semi-implicit damping keeps stiff, small-inertia inputs bounded at the normal 0.5 ms step. This is an averaged equivalent circuit, not a phase-resolved ESC or brush-commutation simulation. Prop inertia must be updated when a real replacement changes it.

The controller’s reference rating is the design's pack at **4 V a cell** (16 V for 4S, as before) and 1.225 kg/m³. Motor thrust ratings, the controller's thrust tables and voltage compensation, the exported airframe and the boards' `vref=` setting all use it, so a 1S or 6S design is rated at its own pack rather than at 16 V. A fixed profile derives thrust at this reference point; actual RPM/current/thrust depend on pack voltage, density, temperature and airflow. Generic prop coefficients use Ct and figure of merit to estimate torque; changing the prop does not identify its pitch, blade shape or Reynolds dependence.

Static measured prop data accepts 2–64 CSV rows:

```text
RPM, thrust N, torque Nm
6000, 1.0, 0.01
12000, 4.0, 0.04
```

These rows are an illustrative format, not measurements. Enter the test density and source/conditions. RPM must increase; thrust must be positive and nondecreasing; torque must be positive. Curves interpolate inside coverage, extrapolate quadratically outside, and warn above the highest measured RPM. They belong to the saved prop radius; changing radius clears the curve. Importing a curve from generic mode freezes an estimated motor profile, which still needs real motor data. Collective pitch requires a pitch-dependent map and does not accept this static fixed-pitch import.

Tip Mach includes rotational speed, estimated axial flow and advancing-blade crossflow. A bounded generic loss above Mach 0.7 reduces thrust and increases torque. Measured static curves already contain their rotational losses, so those are not applied twice; generic corrections extend additional inflow/extrapolation. Sonic-tip RPM is a diagnostic, not a structural or recommended operating limit. An entered manufacturer RPM limit produces an overspeed warning, not a speed governor. There is no assumed efficiency optimum at Mach 0.6 or 60% throttle.

## Battery, power and temperature

Battery mass parts retain their initial mass as an anchor at the design’s saved capacity and cell count. Capacity/cell edits scale their mass and rebuild true/believed mass, CoG and inertia. Editing a battery part’s mass selects manual weight; its Physical model checkbox can re-enable scaling with a new anchor. Scaling assumes unchanged pack construction/specific energy. Pack resistance remains an independent setting. Multiple flagged masses scale together; designers must enter their intended combined weight. A design without a battery part has no power: its motors don't turn and its boards stay dark.

A pack's volts come from its own code: LiPo cells with a resting voltage for their charge, a resistance that grows when cold, worn or nearly empty. What is drawn from it is the motors' current by their code, the configured avionics power, extra per-part device draw, and what the converters take for the boards, the servos and the latches: a converter's code says that too, at every step, for what is asked of it and the volts it gets. A converter or a USB port may shut off by its own code, and takes what it feeds with it. Latches draw while they move, or while they hold, as their code says. Defaults are generic estimates. Braking dissipates rotor energy; regeneration into the battery is not modeled. Avionics is a configured total, not a measured sum for the selected board types.

Motor and battery temperatures use I²R and lumped heat capacity/conductance. Explicit thermal parameters override estimates. Generic motor cooling uses a fixed reference rise independent of the failure threshold; raising a failure threshold no longer changes cooling. Battery thermal mass follows its actual battery-part weight. Existing temperature effects, wear, supervisor sensors and failures remain active. A joint's motor warms and cools too, and its code may weaken it or let go when too hot. ESC temperatures and detailed convection are not modeled.

## Ground contact, grip and wheels

Everything a robot touches with is a point (a small ball) or a wheel's tyre; everything it can touch is the ground, the map's
objects, still or moving, loose things and other robots. The figures below are in `defaults/settings.json` (`contact`), in a
part, a wheel's type or a map's object.

**Pressing.** Each contact point's spring and damping come from the editable `groundContact` formula. The damping (the part of its force that depends on the point's speed) is applied explicitly once a step. On a light, compact airframe it could exceed what one 0.5 ms step resolves, and the drone then chattered on the ground at the step rate, which the 1 kHz IMU aliased into a steady false tilt and acceleration. Each point's damping is therefore capped at what stops its own motion in one step, shared among the touching points: `m_eff·|v|/(n·dt)`, where `m_eff` is the airframe's mass as felt at that point, including its rotational inertia about the centre of mass. Springs, and any damping a step can resolve, are as the formula gives them. Heavier airframes' landings are essentially unchanged.

**Grip** (`gripForce`). Friction holds a thing where it is until it slips. Each touching point remembers the force it holds with:
a stiff, damped spring to where it last held, as stiff as a step allows for the mass that gives way there. Past its grip times
what presses on it, it slips and drags against the sliding. So a robot stands on a slope for good up to the angle whose tangent
is its grip (0.6: 31°) and slides beyond, a wheel can push off, and what stands on a moving thing is carried along.

| Grip of | Where it is set | At first |
|---|---|---|
| a part | its own `grip`, a wheel's type | `contact.grip`, 0.6 |
| a floor | **Environment → Ground grip** | 1 (dry; 0.1 is ice) |
| a map's object | **Map editor → Collision → Grip** | the floor's |
| two robots on each other | `contact.between` | 0.3 |

A touch has the part's times the surface's.

**Wheels** ([types.md](types.md#wheels)). A wheel is a body of its own that turns: with a joint's motor, or freely on its axle, a
caster's fork too. It touches where its rounded rim meets a face or an edge, worked out exactly, so it rolls smoothly over
boards and triangles and climbs a low kerb. A wide one touches at both sides. What its tyre does there is its type's code: how
hard it pushes back, what it holds along and across before it slips, its rolling resistance, and what it takes to turn it on the
spot. Rollers (omni, mecanum) give way across their axles and hold along them.

Not modelled: a grip of its own for sliding, slower than the one for holding; a tyre that creeps or steers by its slip angle; a tyre
that gives sideways; wheels that turn in an assembly that came off. The frame's air drag is a small drone's on every robot. A
robot doesn't push loose cargo along.

## Airflow, aerodynamic data and sensors

Air pressure and temperature set density and sound speed without resizing motor hardware. Rotor loads/wakes, wings, blunt-part drag, body/payload damping and downwash forces use that density.

The existing inflow/ground-effect/descent model also produces a bounded torque correction. The following motor step uses it, coupling aerodynamic thrust changes to RPM, current and heat with one 0.5 ms delay. Its generic 20% profile / 80% induced-power split is an estimate, not a blade-element calculation. Where a wake can intersect another disk, five fixed samples estimate disk-average inflow; separated disks keep one query. Environment settings can select one-point sampling. The sampling approximates partial/coaxial overlap; it is not wake CFD or validated vortex-ring recovery.

Rigid masses accept drag coefficients. Wing parts and wing-shaped frames accept 2–64 angle-degrees/Cl/Cd rows, with source notes. Interpolation uses the supplied coefficients, blending to the generic stall model over 10° outside coverage. Center of pressure remains generic; Reynolds/Mach-dependent polars and compressibility are not inferred.

Optional GPS/RTK obstruction uses five sky rays, cached for at least 0.1 simulated seconds. Poor visibility increases noise or suppresses fixes; stale fixes expire through the existing sensor path. Barometer wash adds a bounded generic pressure/altitude bias at its existing sampling rate. These effects default off and do not represent satellite geometry, multipath, antenna shielding or measured pressure-port behavior.

Sphere/spring collision geometry and rigid multibody dynamics remain approximations; flexible structures, blade-element/CFD solvers and camera image processing were deferred.

## Allocation, diagnostics and smooth playback

The hover envelope and thrust/weight display use driver ceilings, actual voltage/density and motor temperature. The simulated drone flies the design's own flight program (docs/fc-runtime.md), the same one the real drone runs; these ceilings limit what its motor outputs can produce, they are not a physically exact allocation map. Collective feasibility accounts for governor speed, motor load and available duty. They do not replace hardware calibration.

Airframe → **Flight physics** displays battery amps/power, motor electrical/shaft power, device draw, thrust per battery watt, weight/disk area, density, RPM/Mach and warnings. Thrust per watt is a lifting metric, not thermodynamic propulsive efficiency; shaft power includes acceleration work. Summed disk area does not correct overlap or tilt. **Frame timing** reports rolling 240-frame FPS, actual simulation rate and CPU/frame-interval percentiles; CPU timers do not measure asynchronous GPU execution.

The animation loop estimates an **11 ms physics CPU budget per frame** and caps catch-up steps to avoid a feedback loop between slow rendering and more physics work. The fixed 0.5 ms integration and board/sensor rates do not change. Requested fast playback can run slower than its label on a busy device; Frame timing shows the actual rate. This is an estimated budget, not a hard deadline or universal 60 FPS guarantee. See [measured performance](simulation-performance.md).

## Validation

`node tools/test_flight_physics.js` checks reference equations, fixed-hardware prop changes, curves, density, mass scaling, thermal independence, electrical power/charge balance, stiff-step convergence, tip-loss accounting, friction and polar forces. `node tools/test_flight_browser.cjs` checks UI/profile persistence, undo/redo, saved-file validation, browser ceilings/supervisor preservation, GPS/barometer behavior, overlap sampling and generic/brushed/table/collective flight. Existing formula/WASM and hardware integration regressions also pass. These are consistency/integration checks, not independent hardware validation.

`node tools/test_wheels.js` checks grip and wheels against what can be worked out: a robot that stands and one that slides on
slopes, wheels that hold, spin and brake at their grip, rolling without slipping, a turn on the spot, casters that swing round,
kerbs, boards and meshes without a step at their seams, omni and mecanum drives going where their wheels say, a robot carried by
what moves under it, and wheels that come off. No real robot has been measured against it.

`node tools/benchmark_flight.cjs --hardware-gpu` measures production physics batches and full frames. `--baseline` serves tracked files from HEAD. `PLAYWRIGHT_PATH`, `CHROME_PATH` and `BENCH_OUTPUT` customize the local harness. External Three.js must be reachable. Larger/contact-heavy designs, open code/learning panels, sustained learning/calibration, slower devices and hardware measurements need separate coverage.
