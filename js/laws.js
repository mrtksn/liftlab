'use strict';
// The simulator's physics and sensors: every force, motor, battery and sensor reading comes from one of the functions
// below. How the drone flies is its flight program (docs/fc-runtime.md), not this.
//
// Units are SI throughout: m, kg, s, N, N·m, rad.

// ═════════════ Physics (the plant) ═════════════

function rigidBody(I, a, v) {
  // Newton–Euler for one body of the airframe, in its own axes, as 6-vectors [angular; linear]:
  //   f = I·a + v ×* (I·v)
  // I: { m: mass, c: centre of mass, Ic: inertia about the centre of mass }; a: spatial acceleration;
  // v: spatial velocity. f is the net force and torque the body needs. The simulator chains this through
  // every servo joint (recursive Newton–Euler) and solves for the accelerations.
  const w = [v[0], v[1], v[2]], l = [v[3], v[4], v[5]], mc = scl(I.c, I.m);
  const Iv = (x) => { const xw = [x[0], x[1], x[2]], xl = [x[3], x[4], x[5]];
    return [...add(sub(m3v(I.Ic, xw), crs(mc, crs(I.c, xw))), crs(mc, xl)), ...sub(scl(xl, I.m), crs(mc, xw))]; };
  const Ia = Iv(a), h = Iv(v), hn = [h[0], h[1], h[2]], hf = [h[3], h[4], h[5]];
  const vx = [...add(crs(w, hn), crs(l, hf)), ...crs(w, hf)];     // v ×* (I v): gyroscopic and centripetal terms
  return Ia.map((x, i) => x + vx[i]);
}

function gravity(m, g) {
  return [0, 0, -m * g];                                 // weight, world frame
}

function rotorWrench(d, r, T, spin, kappa) {
  // d: rotor axis (unit), r: rotor position from the CoG, both in the body frame
  const F = scl(d, T);                                   // thrust along the axis
  const tau = sub(crs(r, F), scl(d, spin * kappa * T));  // lever-arm torque + drag reaction torque
  return { F, tau };
}

function jointRotation(axis, theta) {
  // Servo joint: rotation by theta about its hinge axis (Rodrigues). Everything attached to the joint turns
  // with it about the joint's pivot: rotors, masses, sensors, further joints.
  const [x, y, z] = unit(axis), c = Math.cos(theta), s = Math.sin(theta), C = 1 - c;
  return [c + x * x * C, x * y * C - z * s, x * z * C + y * s,
          y * x * C + z * s, c + y * y * C, y * z * C - x * s,
          z * x * C - y * s, z * y * C + x * s, c + z * z * C];
}





function bodyDrag(v, wind, w, density) {
  const cd = 0.1;                                        // frame drag [N per m/s of airspeed]; the rotors add their own (rotorAero)
  const cw = 0.002;                                      // rotational damping [N·m per rad/s]
  const scale = (density || 1.225) / 1.225;
  return { F: scl(sub(wind, v), cd * scale), tau: scl(w, -cw * scale) };
}

function cableTension(stretch, stretchRate, m) {
  if (stretch <= 0) return 0;                            // a slack cable carries no load
  const k = m * 15800;                                   // stiffness: ~20 Hz bounce for this payload
  const c = 2 * 0.25 * Math.sqrt(k * m);                 // 25% of critical damping
  return Math.max(0, k * stretch + c * stretchRate);     // cables pull, never push
}

function payloadDrag(v, wind, density) {
  return scl(sub(wind, v), 0.04 * (density || 1.225) / 1.225);  // [N per m/s of airspeed]
}

function groundContact(depth, v) {
  // depth: how far the contact point is inside the surface [m]; v: its velocity in the surface's axes (z out of it)
  const k = 3000, c = 60, mu = 8;                        // stiffness, damping, sliding friction
  const normal = Math.max(0, k * depth - c * v[2]), slip = Math.hypot(v[0], v[1]);
  const drag = Math.min(mu, 0.6 * normal / Math.max(1e-9, slip));
  return [-drag * v[0], -drag * v[1], normal];
}

// ─── Airflow. The simulator uses these to decide what really happens; the controller never sees them.

function motorDynamics(Omega, u, V, p, dt) {
  // A brushless motor and its prop. The ESC puts u·V across the motor; the current is what that voltage
  // leaves after the back-EMF, through the winding resistance (it may go negative: active braking).
  //   i = (u·V − Ke·Ω)/R,   τ = Ke·i,   J·dΩ/dt = τ − kQ·Ω²,   thrust = kT·Ω²,   prop drag torque = kQ·Ω²
  // p: { Ke, R, J, kT, kQ, iMax }, optionally brushDrop/friction, density,
  // lookup table and airflow load factors. Returns speed, winding current, torque and thrust.
  const drop = u > 0 ? (p.brushDrop || 0) : 0;
  const i = clamp((u * V - drop - p.Ke * Omega) / p.R, -0.5 * p.iMax, p.iMax);
  const tau = p.Ke * i;
  const scale = (p.rho || 1.225) / (p.rhoRef || 1.225), qf = p.qFactor ?? 1, tf = p.tFactor ?? 1;
  const load = p.table ? FlightPhysics.loadAt(p, Omega, p.rho, qf, tf).Q : p.kQ * Omega * Omega * scale * qf;
  const friction = Omega > 0 ? (p.friction || 0) : Math.min(p.friction || 0, Math.max(0, tau));
  // Semi-implicit damping avoids stiff low-inertia motors oscillating at the fixed step.
  const damping = p.Ke * p.Ke / p.R + 2 * load / Math.max(1, Omega);
  const O = Math.max(0, Omega + (tau - load - friction) * dt / (p.J + dt * damping));
  const T = p.table ? FlightPhysics.loadAt(p, O, p.rho, qf, tf).T : p.kT * O * O * scale * tf;
  return { Omega: O, i, tau, T };
}

function servoTorque(err, rate, p) {
  // A hobby servo is a geared DC motor with a position loop. Its torque falls linearly with speed:
  //   τ = τ_stall · (sat(err / band) − θ̇ / ω_no-load)
  // So it can't beat its no-load speed, can't push harder than its stall torque, and a heavy or
  // aerodynamically loaded arm drags it off its target. err: target − angle [rad]; rate: angle rate [rad/s];
  // p: { stall [N·m], speed: no-load speed [rad/s], band: error that gives full power [rad] }.
  return p.stall * (clamp(err / p.band, -1, 1) - rate / p.speed);
}

function batteryModel(st, current, dt, p) {
  // A LiPo: its resting voltage follows the usual discharge curve (flat through the middle, falling away below
  // about 15%), and it sags under current through its internal resistance, which grows as the pack empties.
  // Past empty (over-discharge) the voltage collapses. current: total draw [A] (negative when braking motors push
  // charge back). p: { cells still working, capacity [C] after wear, rInt [Ω] at its temperature, cut: disconnected }
  const cells = p ? p.cells : 4, capacity = p ? p.capacity : 1.3 * 3600, rInt = p ? p.rInt : 0.06;
  if (st.soc === undefined) st.soc = 1;
  if (p && p.cut) return 0;
  st.soc = clamp(st.soc - current * dt / Math.max(1, capacity), -0.08, 1);
  const curve = [[-0.08, 2.0], [-0.04, 2.8], [0, 3.2], [0.05, 3.45], [0.1, 3.6], [0.15, 3.67], [0.2, 3.71], [0.3, 3.75], [0.4, 3.79],
    [0.5, 3.83], [0.6, 3.87], [0.7, 3.92], [0.8, 3.98], [0.9, 4.06], [0.95, 4.13], [1, 4.2]];   // [charge, resting volts per cell]
  let ocv = curve[curve.length - 1][1];
  for (let i = 1; i < curve.length; i++) {
    const a = curve[i - 1], b = curve[i];
    if (st.soc <= b[0]) { ocv = a[1] + (b[1] - a[1]) * (st.soc - a[0]) / (b[0] - a[0]); break; }
  }
  const r = rInt * (1 + 1.5 * clamp((0.2 - st.soc) / 0.2, 0, 1.4));   // a nearly empty pack sags more
  return Math.max(0, cells * ocv - r * current);   // terminal voltage [V]
}

function thermalModel(T, P, G, C, Tamb, dt) {
  // A part that heats up and cools down: heat capacity C [J/K], heated by P [W], losing G·(T − Tamb) to the
  // air (G [W/K] grows with airflow). Motors: P = i²R in the windings. Battery: P = I²R inside the pack.
  return T + dt * (P - G * (T - Tamb)) / C;
}

function wakeVelocity(point, rotors, density) {
  // Air velocity that the rotors' wakes induce at `point`, body frame. rotors: [{ p, d, T, R, va }]
  // (p: disc center, d: thrust axis, T: thrust [N], R: prop radius [m], va: oncoming air at the disc, body
  // frame). Wind and forward flight blow the wake sideways as it travels down, so in forward flight the
  // rear rotors fly into the front rotors' wash.
  let w = [0, 0, 0];
  for (const r of rotors) {
    if (r.T <= 0) continue;
    const vh = Math.sqrt(r.T / (2 * (density || 1.225) * Math.PI * r.R * r.R));  // induced velocity at the disc (momentum theory)
    const rel = sub(point, r.p), s = -dot(rel, r.d);               // how far downstream of the disc
    if (s < -r.R) continue;                                        // well above the disc: no effect
    const va = r.va || [0, 0, 0], vs = sub(va, scl(r.d, dot(va, r.d)));   // crosswind at the disc
    const drift = scl(vs, Math.max(0, s) / (1.5 * vh));            // how far the wake has been blown by this depth
    const radial = nrm(sub(add(rel, scl(r.d, s)), drift));
    const Rw = s > 0 ? r.R * (0.71 + 0.29 * Math.exp(-s / r.R)) : r.R;   // the wake contracts to ~0.71 R
    const edge = clamp((1.1 * Rw - radial) / (0.2 * Rw), 0, 1);          // soft wake boundary
    if (edge <= 0) continue;
    const speed = vh * (1 + s / Math.sqrt(s * s + r.R * r.R))            // speeds up to 2·vh below the disc…
      * Math.exp(-Math.max(0, s) / (12 * r.R));                          // …then mixes out far downstream
    w = add(w, scl(r.d, -speed * edge));
  }
  return w;
}

function rotorAero(T, R, vAxial, vInPlane, h, density) {
  // T: thrust this command would make in still air [N]; R: prop radius [m]
  // vAxial: air flowing into the disc from above along its axis [m/s] (climbing, or another rotor's wake)
  // vInPlane: air velocity across the disc, body frame [m/s]; h: height of the disc above the ground [m]
  if (T <= 0) return { T: 0, H: [0, 0, 0], Qfactor: 1 };
  const vh = Math.sqrt(T / (2 * (density || 1.225) * Math.PI * R * R));          // induced velocity in hover
  const ve = nrm(vInPlane);
  let vi = vh;                                                      // induced velocity now (Glauert): edgewise flow lowers it
  for (let n = 0; n < 6; n++) vi = 0.5 * vi + 0.5 * vh * vh / Math.sqrt(ve * ve + (vAxial + vi) ** 2 + 1e-9);
  let k = clamp(1 - 0.5 * (vAxial + vi - vh) / vh, 0.3, 1.3);       // more air through the disc than in hover costs thrust
  const hh = Math.max(h, R / 2);
  const ground = Math.min(1.3, 1 / (1 - (R / (4 * hh)) ** 2));
  k *= ground;                 // ground effect (Cheeseman–Bennett)
  const x = -vAxial / vh;                                           // descending into its own wake…
  k *= 1 - 0.3 * Math.exp(-(((x - 1.2) / 0.45) ** 2)) * Math.exp(-((ve / vh) ** 2));   // …vortex ring state costs up to 30%, less when moving sideways
  const cH = 0.03;                                                  // rotor drag from blade flapping [1/(m/s)]
  // Generic induced/profile power split. The previous step's correction also
  // loads the motor; forward flight and ground effect no longer change thrust alone.
  const Qfactor = clamp(k * (0.2 * (1 + 0.02 * ve * ve / (vh * vh)) + 0.8 * Math.max(0.05, (vAxial + vi) / vh) / Math.sqrt(ground)), 0.15, 2.5);
  return { T: T * k, H: scl(vInPlane, cH * T), Qfactor };
}

function wingAero(u, chord, span, density, polar) {
  // A wing in the air u [m/s] (the air's velocity past it, in the wing's own axes: x toward the leading edge, y along
  // the span, z up from its top). Lift rises with the angle of attack up to a stall at about 15°, then falls off to
  // what a flat plate gives; drag is a base drag, plus the lift's own (induced), plus a flat plate's once stalled.
  // Returns the force [N] in the wing's axes, and how far ahead of the wing's middle it acts (centre of pressure, m:
  // the quarter chord while the flow is attached, the middle once stalled).
  const rho = density || 1.225, S = chord * span, AR = span / Math.max(1e-3, chord);
  const V = Math.hypot(u[0], u[2]); if (V < 1e-3) return { F: [0, 0, 0], xcp: chord / 4 };
  const a = Math.atan2(u[2], -u[0]);                      // angle of attack: air from below and ahead is positive
  const cla = 2 * Math.PI / (1 + 2 / AR), stall = 15 * Math.PI / 180;
  const sa = Math.sin(a), ca = Math.cos(a);
  const att = 1 / (1 + Math.exp((Math.abs(Math.asin(sa)) - stall) / 0.035));   // 1 attached … 0 stalled (blended)
  let cl = att * cla * Math.asin(sa) * Math.sign(ca || 1) + (1 - att) * 2 * sa * ca;
  let cd = 0.02 + att * cl * cl / (Math.PI * 0.8 * AR) + (1 - att) * 1.9 * sa * sa;
  const degrees = a * 180 / Math.PI;
  if (polar && polar.length > 1 && degrees >= polar[0][0] && degrees <= polar[polar.length - 1][0]) {
    let lo = 0, hi = polar.length - 1;
    while (hi - lo > 1) { const m = (hi + lo) >> 1; if (polar[m][0] <= degrees) lo = m; else hi = m; }
    const f = (degrees - polar[lo][0]) / (polar[hi][0] - polar[lo][0]);
    cl = polar[lo][1] + f * (polar[hi][1] - polar[lo][1]); cd = polar[lo][2] + f * (polar[hi][2] - polar[lo][2]);
  } else if (polar && polar.length > 1) {
    const edge = degrees < polar[0][0] ? polar[0] : polar[polar.length - 1];
    const blend = clamp(Math.abs(degrees - edge[0]) / 10, 0, 1);
    cl = edge[1] * (1 - blend) + cl * blend; cd = edge[2] * (1 - blend) + cd * blend;
  }
  const q = 0.5 * rho * V * V * S, d = [u[0] / V, 0, u[2] / V], l = [d[2], 0, -d[0]];   // drag along the air, lift across it
  const F = [q * (cd * d[0] + cl * l[0]), 0.05 * 0.5 * rho * Math.abs(u[1]) * u[1] * S, q * (cd * d[2] + cl * l[2])];   // (and a little drag along the span)
  return { F, xcp: chord / 4 * att };
}

function bluffDrag(u, areas, density, coefficient) {
  // A blunt part (a box, a battery, a hub) in the air u [m/s], its own axes: each face's drag, as a box's
  // (Cd 1.05), on the frontal area it shows that way [m²].
  const rho = density || 1.225, cd = coefficient ?? 1.05, V = nrm(u);
  return [0, 1, 2].map(i => 0.5 * rho * cd * areas[i] * V * u[i]);
}

function wakeLoad(w, area, density) {
  // Force on a part with frontal area [m²] sitting in wake air moving at w [m/s]
  return scl(w, 0.5 * (density || 1.225) * 1.1 * area * nrm(w));
}


// ═════════════ Sensors (what the hardware reports) ═════════════
// Each sensor keeps its own state in `st` between samples (biases, drifts). The simulator supplies the
// true quantity at the sensor's position and mount, and vibration or interference where it applies.
// randn() gives a standard normal random number.

function imuModel(w, f, vib, p, st, dt) {
  // w: true angular rate, f: true specific force (what an ideal accelerometer feels), both in the sensor frame
  // vib: { a, w } motor vibration at the sensor; p: noise, bias and range settings in SI units
  if (!st.bg) {                                          // turn-on bias, different every power-up
    st.bg = [0, 1, 2].map(() => randn() * p.gyroBias);
    st.ba = [0, 1, 2].map(() => randn() * p.accBias);
    // each axis has its own gain error, and the axes aren't quite square to each other or to the package
    const mis = () => { const e = [0, 1, 2].map(() => randn() * (p.misalign || 0)); return [1, -e[2], e[1], e[2], 1, -e[0], -e[1], e[0], 1]; };
    st.Mg = mis().map((v, k) => k % 4 === 0 ? 1 + randn() * (p.scaleErr || 0) : v);
    st.Ma = mis().map((v, k) => k % 4 === 0 ? 1 + randn() * (p.scaleErr || 0) : v);
  }
  w = m3v(st.Mg, w); f = m3v(st.Ma, f);
  for (let i = 0; i < 3; i++) st.bg[i] += randn() * p.gyroDrift * Math.sqrt(dt);   // gyro bias random walk
  const gyro = [0, 1, 2].map(i => clamp(w[i] + vib.w[i] + st.bg[i] + randn() * p.gyroNoise, -p.gyroRange, p.gyroRange));
  const accel = [0, 1, 2].map(i => clamp(f[i] + vib.a[i] + st.ba[i] + randn() * p.accNoise, -p.accRange, p.accRange));
  return { gyro, accel };
}

function magModel(b, interference, p, st) {
  // b: Earth's field in the sensor frame (strength 1); interference: field from nearby motor currents
  if (!st.hi) {
    st.hi = [0, 1, 2].map(() => randn() * p.hardIron);   // hard-iron offset from the airframe
    st.si = [0, 1, 2].flatMap(i => [0, 1, 2].map(j => (i === j ? 1 : 0) + randn() * (p.softIron || 0)));   // soft iron: nearby steel bends the field
  }
  const bb = m3v(st.si, b);
  return [0, 1, 2].map(i => bb[i] + st.hi[i] + interference[i] + randn() * p.noise);
}

function baroModel(alt, p, st, dt) {
  // alt: true altitude of the sensor [m]
  if (st.drift === undefined) st.drift = 0;
  st.drift += randn() * p.drift * Math.sqrt(dt);         // weather and temperature drift
  return alt + st.drift + randn() * p.noise;
}

function posFixModel(pos, vel, p, st, dt) {
  // pos, vel: true position and velocity of the antenna or marker, world frame
  const tau = 30;                                        // how slowly the error wanders [s]
  if (!st.e) st.e = [0, 1, 2].map(() => randn() * p.wander);
  const a = Math.exp(-dt / tau), s = p.wander * Math.sqrt(1 - a * a);
  st.e = st.e.map(x => a * x + s * randn());             // slowly wandering error (Gauss–Markov)
  return {
    p: [0, 1, 2].map(i => pos[i] + st.e[i] * (i === 2 ? 1.5 : 1) + randn() * p.noise),
    v: [0, 1, 2].map(i => vel[i] + randn() * p.velNoise),
  };
}

function flowModel(f, q, p, st, dt) {
  // f: true angular flow of the ground under the camera, sensor frame [rad/s]
  // q: image quality from ground texture, light and height, 0–1. Returns [fx, fy, quality].
  if (!st.s) st.s = [1 + randn() * p.scale, 1 + randn() * p.scale];   // lens and calibration scale error
  if (q < 0.15) return [0, 0, 0];                                     // too dark or featureless: no reading
  if (Math.hypot(f[0], f[1]) > p.maxRate) return [0, 0, 0];           // ground moving too fast across the image
  const sd = p.noise / q;                                             // poorer images, noisier flow
  return [f[0] * st.s[0] + randn() * sd, f[1] * st.s[1] + randn() * sd, q];
}

function rangeModel(d, p, st) {
  // d: true distance to the ground along the sensor's boresight [m]. Returns −1 when out of range.
  if (!(d >= p.minRange && d <= p.maxRange)) return -1;
  return d + randn() * p.noise * (1 + d);                             // noise grows with distance
}

// ═════════════ Servos without angle feedback ═════════════

