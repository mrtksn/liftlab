'use strict';
// The runtime's programs (docs/fc-runtime.md): a project of functions, `tick` the entry, compiled for the ESP32's
// runtime (runner/fc/rt_core.c) and for the IDE's bench, which run the same image.
// Needs js/rn-*.js (and js/math.js for the step runner) loaded first.

const RT_OUT_MAX = 16;     // output channels (rt_core.h RT_OUT_MAX)
const RT_OFF = 1e30;       // OFF in tick: this output's motor is let go (rt_core.h RT_OFF; a propeller's stops)
const RT_PI_OUT_MAX = 32;  // knobs the Pi's program may set (rt_core.h RT_PI_OUT_MAX; a dfb_pi from before 2026-12-09 takes 16)
// The size of pi's out list: RT_OUT_MAX, as a Pi of any age reads it, unless it sets more knobs than that
const rtPiOutList = panel => panel.knobs.filter(k => k.from === 'pi').length > RT_OUT_MAX ? RT_PI_OUT_MAX : RT_OUT_MAX;
const RT_KNOB_MAX = 64;    // knobs a panel may have (rt_core.h RT_KNOB_MAX; a firmware that doesn't say its count takes 32)
const RT_SHOW_MAX = 32;    // values tick may show (RT_SHOW_MAX)
// How big a program the ESP32's runtime takes (fc/esp32/main/flight.c RT_SIZES): at start it takes the largest its
// memory allows and says which in its status ("runtime size: …", rtSizeFrom). An ESP32-S3 takes the first; a firmware
// from before the sizes took the last, and says nothing (RT_SIZE_OLD). code [words of steps], arena [floats: a
// program's memory, inputs and working space], img [bytes].
const RT_SIZES = [{ code: 8192, arena: 2048, img: 40 * 1024, knobs: 64 }, { code: 7168, arena: 2048, img: 40 * 1024, knobs: 64 }, { code: 5120, arena: 1536, img: 28 * 1024, knobs: 64 },
                  { code: 3072, arena: 1024, img: 16 * 1024, knobs: 64 }];
const RT_SIZE_OLD = { ...RT_SIZES[RT_SIZES.length - 1], knobs: 32 };
// The most any ESP32 takes (and the bench runs: fc/board_wasm.c): a program is checked against these as it compiles,
// and against the drone's own size as it's sent (rtTooBig).
const RT_IMG_MAX = RT_SIZES[0].img, RT_ARENA_MAX = RT_SIZES[0].arena, RT_CODE_MAX = RT_SIZES[0].code;
const RT_STATE_MAX = 16;         // memory fields the ESP32's loader keeps by name (rn.h RN_STATE_MAX): more go as one block
// The Pi's program (runner/pi/pi_rt.h): it has more room, and runs at the panel's pi.hz.
// The image: lab_tap.h LAB_IMG_MAX, room for the most code (~4.5 bytes a word) and its self-test. A dfb_pi from before
// 2026-12-16 takes 128 KB and 16384 words, from before 2026-12-10 64 KB, from before 2026-12-05 40 KB: it says which in its hello reply, and the pages send nothing
// bigger (rtPiCapWhy).
const RT_PI_ARENA_MAX = 8192, RT_PI_CODE_MAX = 32768, RT_PI_IMG_MAX = 256 * 1024;
// Why a Pi image (rtPiImage's bytes and words) can't go to a Pi whose dfb_pi takes cap bytes (its hello reply; 0: not
// heard yet), or ''
const RT_PI_UPDATE = 'update the Pi\'s software (Computers → Install, or tools/deploy_pi.sh)';
// The ESP32's and the Pi's words (rt_core.c, pi_rt.h), as the page says them: they say "panic" for every stop, "knobs" for
// the controls.
function rtSay(w) {
  if (!w) return w;
  return w.replace(/^program started \(still panicked: clear to send its outputs\)$/, 'program started: Ready, motors stopped until you press Run')
    .replace(/^started: no program yet$/, 'no program yet: Send changes to the drone')
    .replace(/^cleared: the program's outputs go out$/, 'running: the program\'s outputs go to the motors')
    .replace(/^panic: from the IDE$/, 'stopped from the page: Ready, motors stopped')
    .replace(/^panic: the knobs stopped coming/, 'halted: the page went quiet')
    .replace(/^panic: the program asked$/, 'halted: the program asked to stop (panic: 1)')
    .replace(/^panic: tick is too slow/, 'halted: tick is too slow')
    .replace(/: it flies, the program goes on$/, ': the program goes on by itself')   // (a firmware from before robots that drive)
    .replace(/^stopped: /, 'error: the program failed: ')
    .replace(/pi's s isn't what this runtime gives \(another version\?\)/, `this program is newer than the Pi's software: ${RT_PI_UPDATE} and send again`)
    .replace(/still panicked: the knobs aren't coming/, 'not running: the page\'s controls aren\'t reaching the drone')
    .replace(/still panicked: no program to run/, 'not running: no program')
    .replace(/still panicked: the program stopped \(restart it, or send another\)/, 'not running: the program failed (Run restarts it)')
    .replace(/\(still panicked: clear to send its outputs\)/, '(Ready: Run sends its outputs)')
    .replace(/restarted from a fresh memory \(still panicked: clear to send its outputs\)/, 'restarted from a fresh memory: Ready');
}
const rtPiCapWhy = ({ bytes, words }, cap) => {
  const most = cap && cap <= 128 * 1024 ? 16384 : RT_PI_CODE_MAX, no = (n, unit, max) => `the Pi's program is ${n.toLocaleString()} ${unit}, and the Pi's software takes ${max.toLocaleString()}: ${RT_PI_UPDATE} and send again`;
  return cap && bytes > cap ? no(bytes, 'bytes', cap) : words > most ? no(words, 'words', most) : '';
};
const RT_PI_HZ = 100, RT_PI_HZ_MAX = 500;
// What tick gets as `s`, in this order (rt_core.h rt_sensors: the C fills these floats).
const RT_S_FIELDS = (() => {
  const { num, arr, opt } = RT, V3 = arr(num, 3);
  return [['t', num], ['gyro', V3], ['acc', V3], ['imuOk', num], ['mag', opt(V3)], ['baro', opt(num)], ['baroNew', num],
          ['range', opt(num)], ['vbatt', num], ['panic', num], ['linkAge', num], ['outputs', num]];
})();
const RT_STICKS = ['throttle', 'roll', 'pitch', 'yaw', 'climb'];   // a panel slider the pilot's keys and pads move (pilot.js pilotSticks)
// What the simulator's own controls press or switch on a program's panel (pilot.js, drone-card.js): the drone card's Arm
// and Take off switches, Hold (Space) and Home (H) as buttons.
const RT_PILOT = { arm: 'switch', fly: 'switch', hold: 'button', home: 'button' };
// What a slider does to the gyro (its knob's "filter"), so that LiftLab can draw it over the vibration recorded
// (gyro-spectrum.js): two low-passes in a row, one more for the D, a notch's frequency and its width; and the button
// that records (the program then logs "samples gyro", see rtSamples).
const RT_FILTERS = { lowpass: 'slider', lowpass2: 'slider', dterm: 'slider', notch: 'slider', width: 'slider', follow: 'switch', auto: 'switch', record: 'button' };
const RT_TABS = ['control', 'tuning', 'lab'];   // where a tag's knobs are in LiftLab: the Control tab, the Tuning tab, only the FC lab
const RT_NAME = /^[A-Za-z_$][A-Za-z0-9_$]*$/;
const RT_RESERVED = new Set(['LEAVE', 'OFF', 'tick', 'log', 'trace', 'Math', 'Array', 'C', 'G', 'D2R', 'R2D', 'st', 's', 'knobs', 'dt',
  ...Object.keys(typeof RN_KERNELS !== 'undefined' ? RN_KERNELS : {}), ...Object.keys(typeof RN_HELPERS !== 'undefined' ? RN_HELPERS : {})]);

// An empty project: no output, so the motors stay stopped. What LiftLab ships is in defaults/, not here (rtDefaults).
const RT_BLANK = { files: { tick: 'function tick(st, s, knobs, dt) {\n  return { out: [], show: {}, panic: 0 };\n}\n' }, panel: '{ "knobs": [], "show": [] }\n', constants: '{}\n' };

// A design's starter (software.js designStarter; every preset ships one): the sticks straight to the motors through a
// mixer worked out from the design, and nothing else. outs: the flight controller's outputs in the runtime's order
// (runtimeChannels): a motor { kind: 'esc' | 'brushed', name, pos, dir (its thrust, body axes: x forward, y left,
// z up), spin (+1 counter-clockwise about its thrust), stop (its output stopped), lo, hi (its run from zero to full) }, a servo { kind: 'servo',
// name, center }. The constants lift, roll, pitch and yaw have each motor's share of the throttle (how far it points up), then of roll right,
// pitch forward (nose down) and yaw right, each the torque it gives about that axis (its lever arm; for yaw also
// its drag), scaled so the biggest is 1. Holding the drone level is left to the person: it tips once it lifts.
const RT_STARTER_STICK = 0.15;   // how much of a motor's range a full stick moves it
function rtStarterFor(outs) {
  const ms = outs.filter(o => o.kind !== 'servo'), sv = outs.filter(o => o.kind === 'servo');
  if (!ms.length) return null;
  const c = [0, 1, 2].map(k => ms.reduce((a, m) => a + m.pos[k], 0) / ms.length);   // (about the motors' middle)
  const rows = ms.map(m => {
    const r = [m.pos[0] - c[0], m.pos[1] - c[1], m.pos[2] - c[2]], d = m.dir;
    const tau = [r[1] * d[2] - r[2] * d[1], r[2] * d[0] - r[0] * d[2], r[0] * d[1] - r[1] * d[0]];
    return [Math.max(0, d[2]), tau[0], tau[1], m.spin * d[2] * 0.02 - tau[2]];   // (yaw right: −z; a prop's drag torque ≈ 0.02 m × its thrust)
  });
  for (const k of [1, 2, 3]) { const mx = Math.max(...rows.map(x => Math.abs(x[k]))); for (const x of rows) x[k] = mx > 1e-6 ? x[k] / mx : 0; }
  const r3 = v => Math.round(v * 1000) / 1000 || 0, list = a => '[' + a.join(', ') + ']';
  const constants = '{\n' + [
    ...['lift', 'roll', 'pitch', 'yaw'].map((n, k) => `  "${n}": ${list(rows.map(x => r3(x[k])))}`),
    `  "outStop": ${list(ms.map(m => r3(m.stop ?? m.lo)))}`,
    `  "outLo": ${list(ms.map(m => r3(m.lo)))}`,
    `  "outHi": ${list(ms.map(m => r3(m.hi)))}`,
    `  "stick": ${RT_STARTER_STICK}`,
    ...(sv.length ? [`  "servoCenter": ${list(sv.map(x => r3(x.center)))}`] : []),
  ].join(',\n') + '\n}\n';
  const tick = `function tick(st, s, knobs, dt) {
  // Every loop (1000 times a second). s: the sensors (the IMU in its chip's own axes), knobs: the panel,
  // st: memory between calls. Returns a pulse for each output, in this order: ${outs.map(o => o.name).join(', ')}.
  //
  // This is a starting point: the sticks go straight to the motors through the mixer in the constants: each
  // motor's share of the throttle (C.lift), roll right, pitch forward and yaw right, from where it sits and which
  // way it spins. Nothing here holds the drone
  // level, so it tips over as soon as it lifts. Holding it is yours to write: s.gyro and s.acc say how it turns
  // and leans; add a correction to roll, pitch and yaw below.
  const armed = armDisarm(st, knobs.arm, knobs.throttle);
  // The motor test (LiftLab's Flight tab holds these knobs): disarmed only, one motor or all (${ms.length + 1}) at its throttle.
  const test = armed ? 0 : Math.round(knobs.testMotor);
  const roll = knobs.roll;
  const pitch = knobs.pitch;
  const yaw = knobs.yaw;
  const out = [];
  for (let i = 0; i < ${ms.length}; i++) {
    let u = clamp(knobs.throttle * C.lift[i] + C.stick * (roll * C.roll[i] + pitch * C.pitch[i] + yaw * C.yaw[i]), 0, 1);
    if (!armed) u = test === i + 1 || test === ${ms.length + 1} ? clamp(knobs.testThrottle, 0, 1) : 0;
    out.push(u > 0 ? C.outLo[i] + u * (C.outHi[i] - C.outLo[i]) : C.outStop[i]);
  }
${sv.length ? `  for (let i = 0; i < ${sv.length}; i++) out.push(C.servoCenter[i]);   // (the servos held straight)\n` : ''}  return { out: out, show: { armed: armed, throttle: knobs.throttle }, panic: 0 };
}
`;
  const armDisarm = `function armDisarm(st, sw, throttle) {
  // Arms when the switch goes on with the throttle at the bottom; the switch off disarms.
  // Disarmed, tick sends the ESCs their minimum pulse: that's how an ESC arms itself, too.
  if (st.armed == null) { st.armed = 0; st.was = 1; }   // (a switch already on at the start doesn't arm)
  if (sw < 0.5) st.armed = 0;
  else if (!st.armed && st.was < 0.5 && throttle < 0.05) st.armed = 1;
  st.was = sw;
  return st.armed;
}
`;
  const panel = `{${ms.every(m => m.kind === 'esc') ? `
  "design": { "outStop": "esc.stop", "outLo": "esc.min", "outHi": "esc.max" },` : ''}
  "knobs": [
    { "name": "arm", "kind": "switch", "label": "Arm" },
    { "name": "throttle", "kind": "slider", "min": 0, "max": 1, "step": 0.01, "value": 0, "stick": "throttle" },
    { "name": "roll", "kind": "slider", "min": -1, "max": 1, "step": 0.01, "value": 0, "stick": "roll" },
    { "name": "pitch", "kind": "slider", "min": -1, "max": 1, "step": 0.01, "value": 0, "stick": "pitch" },
    { "name": "yaw", "kind": "slider", "min": -1, "max": 1, "step": 0.01, "value": 0, "stick": "yaw" },
    { "name": "testMotor", "label": "Motor test: which (${ms.length + 1}: all)", "kind": "slider", "min": 0, "max": ${ms.length + 1}, "step": 1, "value": 0, "test": "motor" },
    { "name": "testThrottle", "label": "Motor test: throttle", "kind": "slider", "min": 0, "max": 1, "step": 0.01, "value": 0.1, "test": "throttle" }
  ],
  "show": ["armed", "throttle"]
}
`;
  return { files: { tick, armDisarm }, panel, constants };
}

// The starter of a robot with no propeller: a slider for each motor, sent straight to it. outs, in the runtime's order:
// { name, unit (the slider's: '°'), lo, hi, step, zero: what the output gets for 0, per: what one unit adds to it, dev: its
// name in s.dev when it says where it is (none: null), turns: 'free' for one that turns on and on (its speed is shown) }.
function rtStarterMoves(outs) {
  if (!outs.length) return null;
  const r6 = v => +(+v).toPrecision(6) || 0, list = a => '[' + a.join(', ') + ']', taken = new Set();
  const names = outs.map((o, i) => {
    const w = String(o.name || '').normalize('NFKD').replace(/[^A-Za-z0-9 ]/g, ' ').trim().split(/\s+/).filter(Boolean);
    let n = w.map((x, k) => (k ? x[0].toUpperCase() : x[0].toLowerCase()) + x.slice(1)).join('').slice(0, 20);
    if (!/^[A-Za-z]/.test(n) || RT_RESERVED.has(n)) n = 'motor' + (i + 1);
    const base = n; for (let k = 2; taken.has(n); k++) n = base + k;
    taken.add(n); return n;
  });
  const says = outs.flatMap((o, i) => o.dev ? [{ show: names[i] + (o.turns === 'free' ? 'Rpm' : 'Deg'), is: `s.dev.${o.dev} == null ? 0 : s.dev.${o.dev}.${o.turns === 'free' ? 'speed * 30 / Math.PI' : 'angle * R2D'}` }] : []);
  const tick = `function tick(st, s, knobs, dt) {
  // Every loop (1000 times a second). s: the sensors, knobs: the panel, st: memory between calls.
  // Returns what each motor gets, in this order: ${outs.map(o => o.name).join(', ')}.
  //
  // This is a starting point: each slider goes straight to its motor. The moves are yours to write, in place of the
  // sliders: a step kept in st, a wave of s.t, the angles that put an arm's end where you want it. OFF lets a motor go.
  const out = [];
${names.map((n, i) => `  out.push(send(${i}, knobs.${n}));   // ${outs[i].name} [${outs[i].unit}]`).join('\n')}
${says.length ? `  // What the motors say of themselves is in s.dev: angle [rad], speed [rad/s], … (null: no answer)
  return { out: out, show: {
${says.map(x => `    ${x.show}: ${x.is}`).join(',\n')} }, panic: 0 };` : '  return { out: out, show: {}, panic: 0 };'}
}
`;
  const send = `function send(i, x) {
  // What output i gets for x in its slider's unit (a servo: the pulse [µs] for an angle [°])
  return C.zero[i] + C.unit[i] * x;
}
`;
  const panel = JSON.stringify({ design: { zero: 'out.zero', unit: 'out.unit' },
    knobs: outs.map((o, i) => ({ name: names[i], label: `${o.name} [${o.unit}]`, kind: 'slider', min: o.lo, max: o.hi, step: o.step || 1, value: 0 })), show: says.map(x => x.show) }, null, 2) + '\n';
  const constants = `{\n  "zero": ${list(outs.map(o => r6(o.zero)))},\n  "unit": ${list(outs.map(o => r6(o.per)))}\n}\n`;
  return rtStarterMark({ files: { tick, send }, panel, constants });
}
// A starter LiftLab wrote carries its own hash in its panel ("starter"), so a design whose program nobody has touched
// yet gets a new one as its parts change (software.js swFollowDesign), and an edited one never does.
const rtStarterHash = p => { const { starter, ...panel } = JSON.parse(rtText(p.panel) || '{}'); return rtImageId(new TextEncoder().encode(JSON.stringify([p.files, panel, rtConsts(p)]))); };
const rtStarterMark = p => ({ ...p, panel: JSON.stringify({ ...JSON.parse(p.panel), starter: rtStarterHash(p) }, null, 2) + '\n' });
const rtStarterUntouched = p => { try { const m = JSON.parse(rtText(p?.panel) || '{}').starter; return m != null && m === rtStarterHash(p); } catch (e) { return false; } };

// The knobs made safe (Stop, panic, a new program): the switches off but those marked keep, the throttle stick and
// the motor test down, the other sticks and the sliders marked keep false (a manual throttle) where the panel starts
// them; the other sliders (gains, settings) stay as they are (cur), or as the panel starts them when there's nothing yet.
function rtSafeKnobs(panel, cur) {
  const k = {};
  for (const x of panel.knobs) {
    if (x.kind === 'button') continue;
    const was = cur && cur[x.name] != null ? +cur[x.name] : null;
    k[x.name] = x.kind === 'switch' ? (x.keep ? was ?? x.value : 0)
      : x.stick === 'throttle' || x.test ? x.min : x.stick || x.keep === false ? x.value : was ?? x.value;
  }
  return k;
}

// Whether a knob's place can be saved as where the program starts it (the Save beside it, in the Tuning and Control
// tabs and the FC lab's panel): the sliders and the switches marked keep, not the sticks, the motor test, a slider marked
// keep false (a manual throttle) or switches that start off every time (Arm)
const rtKnobKeepable = k => !!k && !k.stick && !k.test && k.keep !== false && (k.kind === 'slider' || (k.kind === 'switch' && !!k.keep));
const rtKnobDiffers = (k, was, v) => k.kind === 'switch' ? !!was !== !!v : Math.abs(was - v) > Math.max(1e-6, k.step / 4);
// The digits a slider's value is shown and saved with (from its step); a switch saves 0 or 1
const rtKnobDigits = k => k.step >= 1 ? 0 : k.step >= 0.1 ? 1 : k.step >= 0.01 ? 2 : 3;
const rtKnobRound = (k, v) => k.kind === 'switch' ? (v ? 1 : 0) : +(+v).toFixed(rtKnobDigits(k));

// The panel's tags: [{ name, tab, about, constants: { name: what it is } }], in the order they're shown. A knob names its
// tag ("tag"); a constant is listed in one (a constant has no place of its own to say it). LiftLab groups both by them.
// What has no tag: rtTagged puts a knob in the Control tab, a constant under "Not tagged".
function rtTags(list) {
  if (list == null) return [];
  if (!Array.isArray(list)) throw new Error('panel: tags is a list: [{ "name": "Filters", "tab": "control" | "tuning" | "lab", "about": "…", "constants": { "name": "what it is" } }]');
  const out = [], had = new Map();
  for (const t of list) {
    const name = t && typeof t.name === 'string' ? t.name.trim() : '';
    if (!name) throw new Error('panel: a tag needs a name');
    if (out.some(x => x.name === name)) throw new Error(`panel: two tags are called ${name}`);
    const tab = t.tab ?? 'tuning';
    if (!RT_TABS.includes(tab)) throw new Error(`panel: tag ${name}: tab is ${RT_TABS.map(x => `"${x}"`).join(', ')}`);
    const c = Array.isArray(t.constants) ? Object.fromEntries(t.constants.map(n => [n, ''])) : t.constants ?? {};
    if (typeof c !== 'object') throw new Error(`panel: tag ${name}: constants is a list of names, or { "name": "what it is" }`);
    for (const n of Object.keys(c)) {
      if (!RT_NAME.test(n)) throw new Error(`panel: tag ${name}: ${JSON.stringify(n)} isn't a constant's name`);
      if (had.has(n)) throw new Error(`panel: the constant ${n} is in two tags (${had.get(n)}, ${name})`);
      had.set(n, name);
    }
    out.push({ name, tab, about: typeof t.about === 'string' ? t.about : '', constants: Object.fromEntries(Object.entries(c).map(([n, a]) => [n, typeof a === 'string' ? a : ''])) });
  }
  return out;
}
// A program without tags (written before there were any, or by hand) is grouped all the same: its knobs and constants
// that LiftLab's own programs have too go under the tags those give them. Those programs are LiftLab's
// defaults, so a page loads them once (rtTagsLoad); with them come the names older versions of them had (oldTags).
const RT_KNOWN = { tags: [], knobs: new Map(), n: 0 };   // (n goes up when they are loaded: draw the groups again)
function rtTagsKnow(panels, oldTags = {}) {
  const tags = [], knobs = new Map(), had = new Set();
  for (const text of panels) {
    let p; try { p = rtPanel(text); } catch (e) { continue; }
    for (const t of p.tags) {
      let to = tags.find(x => x.name === t.name); if (!to) tags.push(to = { ...t, constants: {} });
      for (const [n, a] of Object.entries(t.constants)) if (!had.has(n)) { had.add(n); to.constants[n] = a; }
    }
    for (const k of p.knobs) if (k.tag && !knobs.has(k.name)) knobs.set(k.name, { tag: k.tag, label: k.label });
  }
  for (const [name, own] of Object.entries(oldTags)) {
    const to = tags.find(t => t.name === name); if (!to) continue;
    for (const n in own) { if (!had.has(n)) { had.add(n); to.constants[n] = own[n]; } if (!knobs.has(n)) knobs.set(n, { tag: name, label: n }); }
  }
  Object.assign(RT_KNOWN, { tags, knobs, n: RT_KNOWN.n + 1 });
}
let rtTagsComing = null;
const rtTagsLoad = () => rtTagsComing ||= rtDefaults().then(d => rtTagsKnow(d.programs.map(p => p.project.panel), d.oldTags)).catch(() => { rtTagsComing = null; });   // (they didn't come: ask again the next time)
// The panel with LiftLab's tags, if it has none of its own and they are known; else as it is
function rtTagsFor(panel, C = {}) {
  if ((panel.tags || []).length || !RT_KNOWN.tags.length) return panel;
  const names = Object.keys(C), where = new Map(RT_KNOWN.tags.flatMap(t => Object.keys(t.constants).map(n => [n, t.name])));
  // (what a constant is, only when the program looks like one of LiftLab's: elsewhere the same name may mean something else)
  const ours = names.filter(n => where.has(n)).length * 2 >= names.length;
  // (a constant that is a slider by now has the slider's tag)
  const tags = RT_KNOWN.tags.map(t => ({ ...t, constants: Object.fromEntries([...Object.entries(t.constants), ...names.filter(n => !where.has(n) && RT_KNOWN.knobs.get(n)?.tag === t.name).map(n => [n, RT_KNOWN.knobs.get(n).label])].map(([n, a]) => [n, ours ? a : ''])) }));
  return { ...panel, tags, borrowed: true, knobs: panel.knobs.map(k => ({ ...k, tag: k.tag || (k.from === 'pi' ? 'Set by the Pi' : RT_KNOWN.knobs.get(k.name)?.tag) })) };
}
// A panel's knobs and the program's constants (text or object) by tag, in the tags' order, then what has none:
// [{ name, tab, about, knobs, constants: [{ name, value, about }] }], the empty ones left out.
function rtTagged(panel, constants) {
  let C = constants; try { if (typeof C === 'string') C = JSON.parse(C || '{}'); } catch (e) { C = {}; }
  C = C && typeof C === 'object' ? C : {};
  panel = rtTagsFor(panel, C); panel = { ...panel, knobs: panel.knobs.filter(k => !k.off) };   // (off: this design has no use for it)
  const groups = (panel.tags || []).map(t => ({ name: t.name, tab: t.tab, about: t.about, knobs: panel.knobs.filter(k => k.tag === t.name),
    constants: Object.keys(t.constants).filter(n => Object.hasOwn(C, n)).map(n => ({ name: n, value: C[n], about: t.constants[n] })) }));
  const inTag = new Set((panel.tags || []).flatMap(t => Object.keys(t.constants))), loose = panel.knobs.filter(k => !k.tag), rest = Object.keys(C).filter(n => !inTag.has(n));
  const some = (panel.tags || []).length > 0;
  groups.push({ name: some ? 'Other controls' : 'Controls', tab: 'control', about: '', knobs: loose.filter(k => k.kind !== 'pi'), constants: [] });
  groups.push({ name: 'Set by the Pi', tab: 'lab', about: '', knobs: loose.filter(k => k.kind === 'pi'), constants: [] });
  groups.push({ name: some ? 'Not tagged' : 'Constants', tab: 'tuning', about: '', knobs: [], constants: rest.map(n => ({ name: n, value: C[n], about: '' })) });
  return groups.filter(g => g.knobs.length || g.constants.length);
}
// A project with other constants' values and other starting values of its knobs (the names it has), or null when nothing
// changes. Its text otherwise as it was written.
// Constants that are the design's own settings (the panel's "design": { "constant": "esc.min" }): one value, kept in the
// design and in the program alike, so that changing it in either place changes both. vals: the design's, { key: value }
// (software.js designValues); a list constant has it for each motor.
const RT_DESIGN = { 'esc.stop': 'the ESCs\' stop pulse', 'esc.min': 'the ESCs\' start pulse', 'esc.max': 'the ESCs\' full-throttle pulse', 'battery.low': 'the battery\'s low limit',
  'mix.lift': 'each output\'s share of the lift', 'mix.roll': 'of rolling right', 'mix.pitch': 'of the nose going down', 'mix.yaw': 'of turning left', 'mix.mid': 'a servo\'s middle pulse (0: a motor)', 'mix.span': 'a servo\'s pulse at full deflection, from its middle',
  'out.zero': 'what each output sends for 0', 'out.unit': 'what one unit more adds (a servo: a degree)',
  'wheel.kind': 'what each output turns (0: no wheel; a wheel, told 1: how much of its power, 2: a speed its motor holds, 3: a torque)', 'wheel.top': 'how fast it turns at most [rad/s]', 'wheel.full': 'what it is sent for that, from its zero',
  'wheel.start': 'how much of that it needs to begin to turn (0 to 1)', 'wheel.quick': 'how fast it speeds up from standing with all of them at full [rad/s²]',
  'wheel.step': 'how far it turns for one count of its encoder [rad] (0: nothing counts it)',
  'wheel.ahead': 'how fast it turns for 1 m/s ahead [rad/s]', 'wheel.left': 'for 1 m/s to the left', 'wheel.turn': 'for turning left 1 rad a second',
  'wheel.wayAhead': 'how far ahead the robot is for each radian it turned [m]', 'wheel.wayLeft': 'how far to the left [m]', 'wheel.wayTurn': 'how far turned left [rad]',
  'wheel.about': 'how far ahead of its middle the robot turns about [mm] (0: one that goes sideways too)',
  'leg.outs': 'on two legs with a wheel each: the outputs (from 0) of the left hip, knee and wheel, then the right\'s', 'leg.bones': 'how long a thigh and a shin are [m], how far from straight down when folded [deg]',
  'leg.body': 'what rides on the hips: mass [kg], how far ahead of them, how far over them [m], how hard it is to tip [kg·m²]', 'leg.weights': 'what a knee carries, what an axle does [kg], how hard a wheel and its motor are to spin [kg·m²]' };
function rtDesignLinks(project) {
  let P; try { P = JSON.parse(rtText(project?.panel) || '{}'); } catch (e) { return {}; }
  const d = P.design; return d && typeof d === 'object' && !Array.isArray(d) ? Object.fromEntries(Object.entries(d).filter(([n, k]) => RT_NAME.test(n) && Object.hasOwn(RT_DESIGN, k))) : {};
}
const rtNear = (a, b) => Math.abs(a - b) < 0.02;
// (a list's one value, or null when its motors differ: those are the program's own then)
const rtOne = v => Array.isArray(v) ? (v.length && v.every(x => x === v[0]) ? v[0] : null) : typeof v === 'number' ? v : null;
function rtConsts(project) { try { const C = JSON.parse(rtText(project?.constants) || '{}'); return C && typeof C === 'object' ? C : {}; } catch (e) { return {}; } }
// The program with the design's values in it; the same object when it has them already
function rtFromDesign(project, vals) {
  const C = rtConsts(project), put = {};
  for (const [n, key] of Object.entries(rtDesignLinks(project))) {
    if (Array.isArray(vals?.[key])) { if (Array.isArray(C[n]) && !rtSame(C[n], vals[key])) put[n] = vals[key]; continue; }   // (the mixer: the design's)
    const v = vals?.[key], was = rtOne(C[n]); if (!Number.isFinite(v) || was == null || rtNear(was, v)) continue;
    put[n] = Array.isArray(C[n]) ? C[n].map(() => v) : v;
  }
  const test = rtMotorTest(project), all = test && 1 + (test.of === 'mix.mid' ? vals?.[test.of]?.filter(x => x === 0).length : vals?.[test.of]?.filter(Boolean).length);   // (the motor test's knob: one past the last motor is all of them)
  if (Object.keys(put).length) project = rtEditValues(project, { constants: put }) || project;
  return all > 1 && test.max !== all ? { ...project, panel: JSON.stringify({ ...test.P, knobs: test.P.knobs.map(k => k.test === 'motor' ? { ...k, max: all } : k) }, null, 2) + '\n' } : project;
}
// (of: what says which outputs those are: the propellers' or the wheels')
function rtMotorTest(project) {
  const links = Object.values(rtDesignLinks(project)), of = ['mix.mid', 'wheel.kind'].find(k => links.includes(k)); if (!of) return null;
  const P = JSON.parse(rtText(project.panel)), k = (P.knobs || []).find(k => k.test === 'motor'); return k ? { P, max: k.max, of } : null;
}
// The mixer: how much of each output makes the lift, a roll to the right, the nose go down, a turn to the left, with as
// little else as can be. outs, in the outputs' order: { f: [its lift, its torques about x, y, z] at full (a motor: all
// its throttle; a servo: its full deflection at the hover), servo: { mid, span }, bend: how far its
// thrust curve is from a straight line, thrust ∝ (1-bend)u + bend·u² }; weight: the lift that hovers; inertia:
// about x, y [kg·m²]. Null when they can't do all four.
// (the least-squares inverse; each column's largest share is 1. A motor gives no less than none, so the program keeps
// room for what is asked: stabilize.)
const MIX_TURN = 150;   // [rad/s²] a design that rolls or pitches slower than this at a full share gets larger shares, so the program's gains suit it too (its servos still stop at their range)
function rtMixer(outs, weight, inertia) {
  const n = outs.length, size = [0, 1, 2, 3].map(k => Math.max(...outs.map(o => Math.abs(o.f[k])), 1e-9));
  const B = [0, 1, 2, 3].map(k => outs.map(o => o.f[k] / size[k]));
  const M = B.map((a, i) => [...B.map(b => a.reduce((s, x, j) => s + x * b[j], 0)), ...[0, 1, 2, 3].map(j => +(i === j))]);   // [B·Bᵀ | 1]
  for (let c = 0; c < 4; c++) {
    let p = c; for (let i = c + 1; i < 4; i++) if (Math.abs(M[i][c]) > Math.abs(M[p][c])) p = i;
    if (Math.abs(M[p][c]) < 1e-6) return null; [M[c], M[p]] = [M[p], M[c]];
    const d = M[c][c]; M[c] = M[c].map(x => x / d);
    for (let i = 0; i < 4; i++) if (i !== c) { const q = M[i][c]; M[i] = M[i].map((x, j) => x - q * M[c][j]); }
  }
  const X = outs.map((o, j) => [0, 1, 2, 3].map(k => B.reduce((s, b, i) => s + b[j] * M[i][4 + k], 0)));
  // Thrust into throttle, at the hover: a lift takes the throttle that gives it, a correction the curve's slope there
  const bent = outs.map((o, j) => { const b = o.servo ? 0 : o.bend || 0, T = Math.max(0, Math.min(1, X[j][0] * weight / size[0])); return { u: b ? (b - 1 + Math.sqrt((1 - b) ** 2 + 4 * b * T)) / (2 * b) : T, b }; });
  outs.forEach((o, j) => { if (o.servo) return; const { u, b } = bent[j], T = X[j][0] * weight / size[0]; if (T > 1e-6) X[j][0] *= u / T; for (const k of [1, 2, 3]) X[j][k] /= 1 - b + 2 * b * u; });
  const col = k => { const mx = Math.max(...X.map(x => Math.abs(x[k])), 1e-9); return X.map(x => Math.round(x[k] / mx * 100) / 100 + 0); };
  let mix = { lift: col(0), roll: col(1), pitch: col(2), yaw: col(3) };
  [['roll', 1], ['pitch', 2]].forEach(([k, i]) => { const a = outs.reduce((s, o, j) => s + o.f[i] * mix[k][j], 0) / inertia[i - 1]; if (a < MIX_TURN) mix[k] = mix[k].map(x => Math.round(x * MIX_TURN / a * 100) / 100); });
  // four equal motors in an X: each one's full share (what is left of the sums is how the weights were guessed)
  if (n === 4 && outs.every(o => !o.servo) && Object.values(mix).flat().every(x => Math.abs(Math.abs(x) - 1) < 0.25)) mix = Object.fromEntries(Object.entries(mix).map(([k, v]) => [k, v.map(Math.sign)]));
  return { 'mix.lift': mix.lift, 'mix.roll': mix.roll, 'mix.pitch': mix.pitch, 'mix.yaw': mix.yaw, 'mix.mid': outs.map(o => o.servo ? o.servo.mid : 0), 'mix.span': outs.map(o => o.servo ? o.servo.span : 0) };
}
// What the design takes from a program put into it in prev's place: { key: value }. A value edited in a linked program,
// and the value a program flew with before it was linked; anything else is the design's to say (rtFromDesign).
function rtToDesign(project, prev, vals) {
  const C = rtConsts(project), P = rtConsts(prev), had = rtDesignLinks(prev), out = {};
  // A flight program from before the mixer flew four motors in an X, turning as its yawSign says. One that was
  // calibrated has flown that way, so the design's motors take it.
  const X = { roll: [1, 1, -1, -1], pitch: [-1, 1, 1, -1], yaw: [1, -1, 1, -1] };
  if (Math.abs(P.yawSign) === 1 && !P.mixYaw && C.mixYaw && P.levelZ?.some(x => x) && rtSame(vals?.['mix.roll'], X.roll) && rtSame(vals['mix.pitch'], X.pitch)) {
    const yaw = X.yaw.map(x => x * P.yawSign); if (!rtSame(yaw, vals['mix.yaw'])) out['mix.yaw'] = yaw;
  }
  for (const [n, key] of Object.entries(rtDesignLinks(project))) {
    const v = rtOne(C[n]), was = rtOne(P[n]), d = vals?.[key]; if (v == null || was == null || !Number.isFinite(d) || rtNear(v, d)) continue;
    if (had[n] === key || rtNear(v, was)) out[key] = v;
  }
  return out;
}
function rtEditValues(project, { constants = {}, knobs = {} }) {
  let C, P; try { C = JSON.parse(rtText(project.constants) || '{}'); P = JSON.parse(rtText(project.panel) || '{}'); } catch (e) { return null; }
  let c = false, p = false;
  for (const n in constants) if (Object.hasOwn(C, n) && !rtSame(C[n], constants[n])) { C[n] = constants[n]; c = true; }
  for (const k of P.knobs || []) if (Object.hasOwn(knobs, k.name) && k.from !== 'pi' && k.kind !== 'button' && k.value !== knobs[k.name]) { k.value = knobs[k.name]; p = true; }
  if (!c && !p) return null;
  return { ...project, ...(c ? { constants: JSON.stringify(C, null, 2) + '\n' } : {}), ...(p ? { panel: JSON.stringify(P, null, 2) + '\n' } : {}) };
}
// A log line that is a recording, not words: log('samples NAME', samples a second, the first one's number, the values
// [x, y, z, x, y, z, …]), as many lines as it takes. parts: rtDecode's. { name, rate, first, values }, or null.
function rtSamples(parts) {
  const m = /^samples (\w+)$/.exec(parts[0]?.label || ''), v = parts.slice(1);
  if (!m || v.length !== 3 || typeof v[0].value !== 'number' || typeof v[1].value !== 'number') return null;
  const x = v[2].value; if (!Array.isArray(x) && !ArrayBuffer.isView(x)) return null;
  return { name: m[1], rate: Math.round(v[0].value), first: v[1].value, values: Array.from(x) };
}

// A control's name on a button and in a message: its label, without what is in brackets
const rtLabel = k => { const s = (k.label || k.name).replace(/\s*\(.*/, '') || k.name; return s.charAt(0).toUpperCase() + s.slice(1); };
// A project's panel as its design has it: the controls that design has no use for are off
function rtPanelOf(project) {
  const slow = project.files?.pi != null, p = rtPanel(project.panel); p.slow = slow; if (!p.knobs.some(k => k.with)) return p;   // (slow: it has a part on the Pi)
  let C = project.constants; try { if (typeof C === 'string') C = JSON.parse(C || '{}'); } catch (e) { return p; } return { ...rtPanel(project.panel, C || {}), slow };
}
// Whether a constant has something other than 0 in it (a list: any of it)
const rtSome = v => Array.isArray(v) ? v.some(rtSome) : !!v;
// The panel, checked: { knobs: [{ name, kind: 'slider' | 'switch' | 'button', min, max, step, value, stick, test, keep, pilot, ack, with, off }], show: [names] }.
// C: the program's constants, if they are to say which controls this design has no use for (a control's "with": off).
function rtPanel(panel, C = null) {
  const p = typeof panel === 'string' ? JSON.parse(panel || '{}') : (panel || {});
  const knobs = [], show = [], seen = new Set(), tags = rtTags(p.tags);
  for (const k of p.knobs || []) {
    if (!k || !RT_NAME.test(k.name || '')) throw new Error(`panel: a knob's name must be a plain name (${JSON.stringify(k && k.name)})`);
    if (seen.has(k.name)) throw new Error(`panel: two knobs are called ${k.name}`);
    seen.add(k.name);
    if (k.tag != null && !tags.some(t => t.name === k.tag)) throw new Error(`panel: knob ${k.name}: there is no tag ${JSON.stringify(k.tag)} (tags: ${tags.map(t => t.name).join(', ') || 'none yet'})`);
    const tag = k.tag != null ? { tag: k.tag } : {};
    if (k.from != null && k.from !== 'pi' && k.from !== 'ide') throw new Error(`panel: knob ${k.name}: from is "ide" (a control on the panel) or "pi" (the Pi's program sets it)`);
    if (k.from === 'pi') {   // set by the Pi's program (its out, in this order); its value until then, and when the Pi's program isn't running
      const min = +(k.min ?? -1e6), max = +(k.max ?? 1e6);
      if (!(max > min)) throw new Error(`panel: knob ${k.name}: max must be more than min`);
      knobs.push({ name: k.name, kind: 'pi', from: 'pi', min, max, step: 0, value: Math.min(max, Math.max(min, +(k.value ?? 0))), label: k.label || k.name, ...tag });
      continue;
    }
    const kind = k.kind || 'slider';
    if (!['slider', 'switch', 'button'].includes(kind)) throw new Error(`panel: knob ${k.name}: kind is slider, switch or button`);
    const min = kind === 'slider' ? +(k.min ?? 0) : 0, max = kind === 'slider' ? +(k.max ?? 1) : 1;
    if (!(max > min)) throw new Error(`panel: knob ${k.name}: max must be more than min`);
    // (a hold labelled Stop, as the flight program had it, reads as the button that stops the motors: Hold here)
    const value = kind === 'button' ? 0 : Math.min(max, Math.max(min, +(k.value ?? min)));
    if (k.stick != null && (kind !== 'slider' || !RT_STICKS.includes(k.stick))) throw new Error(`panel: knob ${k.name}: stick is one of ${RT_STICKS.join(', ')}, on a slider (the pilot's keys and pads move it)`);
    if (k.test != null && (kind !== 'slider' || !['motor', 'throttle'].includes(k.test))) throw new Error(`panel: knob ${k.name}: test is "motor" (which: 1 the first, one past the last all of them) or "throttle", on a slider (LiftLab's motor test holds it)`);
    if (k.keep != null && (!(kind === 'switch' || kind === 'slider') || typeof k.keep !== 'boolean')) throw new Error(`panel: knob ${k.name}: keep is true or false, on a switch (true: a setting that Stop leaves as it is) or a slider (false: it starts from its value every time, and isn't kept)`);
    if (k.with != null && !RT_NAME.test(k.with)) throw new Error(`panel: knob ${k.name}: with is a constant's name: the control is there while that isn't 0`);
    if (k.ack != null && typeof k.ack !== 'boolean') throw new Error(`panel: knob ${k.name}: ack is true: the program must answer it (a log line about it, or "${k.name} refused: why")`);
    if (k.view != null && (kind === 'slider' || typeof k.view !== 'boolean')) throw new Error(`panel: knob ${k.name}: view is true, on a button or a switch: it is on the 3D view too`);
    if (k.pilot != null && RT_PILOT[k.pilot] !== kind) throw new Error(`panel: knob ${k.name}: pilot is ${Object.entries(RT_PILOT).map(([a, b]) => `"${a}" (a ${b})`).join(', ')}: the simulator's control that works it`);
    if (k.pilot != null && knobs.some(x => x.pilot === k.pilot)) throw new Error(`panel: two knobs have pilot "${k.pilot}"`);
    if (k.filter != null && RT_FILTERS[k.filter] !== kind) throw new Error(`panel: knob ${k.name}: filter is ${Object.entries(RT_FILTERS).map(([a, b]) => `"${a}" (a ${b})`).join(', ')}: what it does to the gyro, for LiftLab's picture of it`);
    if (k.filter != null && knobs.some(x => x.filter === k.filter)) throw new Error(`panel: two knobs have filter "${k.filter}"`);
    knobs.push({ name: k.name, kind, min, max, step: kind === 'slider' ? +(k.step || (max - min) / 100) : 1, value, label: k.pilot === 'hold' && /^(stop|hold)$/i.test(k.label || '') ? 'Hold here' : k.label || k.name, ...(k.stick ? { stick: k.stick } : {}), ...(k.test ? { test: k.test } : {}), ...(typeof k.keep === 'boolean' && (k.keep || kind === 'slider') ? { keep: k.keep } : {}), ...(k.view ? { view: true } : {}), ...(k.pilot ? { pilot: k.pilot } : {}), ...(k.ack ? { ack: true } : {}), ...(k.with ? { with: k.with, ...(C && !rtSome(C[k.with]) ? { off: true } : {}) } : {}), ...(k.filter ? { filter: k.filter } : {}), ...tag });
  }
  const pi = { show: [], hz: RT_PI_HZ, cover: null };
  if (p.pi != null) {
    if (typeof p.pi !== 'object' || Array.isArray(p.pi)) throw new Error('panel: pi is { "show": [names], "hz": its rate }');
    for (const n of p.pi.show || []) {
      if (!RT_NAME.test(n || '')) throw new Error(`panel: pi.show: ${JSON.stringify(n)} isn't a plain name`);
      if (pi.show.includes(n)) throw new Error(`panel: pi.show lists ${n} twice`);
      pi.show.push(n);
    }
    if (p.pi.hz != null) { pi.hz = +p.pi.hz; if (!(pi.hz >= 1 && pi.hz <= RT_PI_HZ_MAX)) throw new Error(`panel: pi.hz: 1 to ${RT_PI_HZ_MAX} a second`); }
    if (p.pi.cover != null) pi.cover = rtCover(p.pi.cover, pi.show);
  }
  if (pi.show.length > RT_SHOW_MAX) throw new Error(`panel: pi.show: ${pi.show.length} values, the runtime takes ${RT_SHOW_MAX}`);
  for (const n of p.show || []) {
    if (!RT_NAME.test(n || '')) throw new Error(`panel: show: ${JSON.stringify(n)} isn't a plain name`);
    if (show.includes(n)) throw new Error(`panel: show lists ${n} twice`);
    show.push(n);
  }
  if (knobs.length > RT_KNOB_MAX) throw new Error(`panel: ${knobs.length} knobs, the runtime takes ${RT_KNOB_MAX}`);
  if (show.length > RT_SHOW_MAX) throw new Error(`panel: ${show.length} values to show, the runtime takes ${RT_SHOW_MAX}`);
  const attitude = p.attitude;
  if (attitude != null) {
    if (typeof attitude !== 'object' || Array.isArray(attitude) || !['deg', 'rad'].includes(attitude.units ?? 'deg')) {
      throw new Error('panel: attitude needs roll and pitch field names and units of "deg" or "rad"');
    }
    if (!show.includes(attitude.roll) || !show.includes(attitude.pitch) ||
        (attitude.yaw != null && !show.includes(attitude.yaw))) {
      throw new Error('panel: attitude fields must be listed in show');
    }
    const w = attitude.when;   // (the program knows its attitude only while this value is that: calibrated, say)
    if (w != null && (typeof w !== 'object' || !show.includes(w.show) || !Number.isFinite(w.is))) throw new Error('panel: attitude: when is { "show": a value in show, "is": a number }');
  }
  // filtered: the program's own filtered readings, drawn beside the raw ones in the charts (flight-views.js):
  // { gyro: { x, y, z, units: "rad" | "deg" } (turn rates in the drone's axes, per second), height: a name (m),
  //   when: { show, is } (they mean something only while that value is that: calibrated, say) }
  const filtered = p.filtered;
  if (filtered != null) {
    const bad = m => { throw new Error('panel: filtered: ' + m); };
    if (typeof filtered !== 'object' || Array.isArray(filtered)) bad('is { "gyro": { "x", "y", "z": names in show, "units": "rad" or "deg" }, "height": a name in show, "when": { "show", "is" } }');
    for (const k of Object.keys(filtered)) if (!['gyro', 'height', 'when'].includes(k)) bad(`${k}: not one of gyro, height, when`);
    const g = filtered.gyro;
    if (g != null && (typeof g !== 'object' || !['x', 'y', 'z'].every(a => show.includes(g[a])) || !['deg', 'rad'].includes(g.units ?? 'rad'))) bad('gyro is { "x", "y", "z": names in show, "units": "rad" or "deg" }');
    if (filtered.height != null && !show.includes(filtered.height)) bad('height is a name in show');
    const w = filtered.when; if (w != null && (typeof w !== 'object' || !show.includes(w.show) || !Number.isFinite(w.is))) bad('when is { "show": a value in show, "is": a number }');
  }
  // goals: where the program wants the drone and where it thinks it is, for LiftLab's gauges (rtGoals): { one of
  // RT_GOALS: the name it shows that by, in show or pi.show }. What isn't named goes by RT_GOALS' own name.
  const goals = p.goals;
  if (goals != null) {
    if (typeof goals !== 'object' || Array.isArray(goals)) throw new Error(`panel: goals is { "what": a name in show or pi.show }, what one of ${Object.keys(RT_GOALS).join(', ')}`);
    for (const [k, n] of Object.entries(goals)) {
      if (!Object.hasOwn(RT_GOALS, k)) throw new Error(`panel: goals: ${k}: not one of ${Object.keys(RT_GOALS).join(', ')}`);
      if (!show.includes(n) && !pi.show.includes(n)) throw new Error(`panel: goals: ${k}: ${JSON.stringify(n)} isn't in show or pi.show`);
    }
  }
  if (p.design != null) {
    if (typeof p.design !== 'object' || Array.isArray(p.design)) throw new Error('panel: design is { "a constant": one of ' + Object.keys(RT_DESIGN).map(k => `"${k}"`).join(', ') + ' }');
    for (const [n, k] of Object.entries(p.design)) if (!Object.hasOwn(RT_DESIGN, k)) throw new Error(`panel: design: ${n}: ${JSON.stringify(k)} isn't one of ${Object.keys(RT_DESIGN).join(', ')}`);
  }
  if (p.balances != null && typeof p.balances !== 'boolean') throw new Error('panel: balances is true when the program holds the robot up on its wheels');
  const cover = p.cover != null ? rtFcCover(p.cover, show) : null, state = p.state != null ? rtStateWords(p.state, show) : null;
  if (cover && !pi.cover && p.pi != null) throw new Error('panel: cover needs pi.cover: the Pi tells the ESP32 about it');
  const piSets = knobs.filter(k => k.from === 'pi').length;
  if (piSets > RT_PI_OUT_MAX) throw new Error(`panel: ${piSets} knobs "from": "pi"; the Pi's program sets at most ${RT_PI_OUT_MAX}`);
  // (jobs: work beside the program, on the Pi or the ground: rt-jobs.js)
  const jobs = typeof rtJobList === 'function' ? rtJobList(p.jobs, knobs, show, pi.show) : [];
  return { tags, knobs, show, pi, cover, state, jobs, design: p.design || {}, piKnobs: knobs.filter(k => k.from === 'pi'), ...(attitude ? { attitude } : {}), ...(filtered ? { filtered } : {}), ...(goals ? { goals } : {}) };
}

// pi.cover: while one of the Pi program's own values (show) is one of these (is), the program is flying, and it flies on
// without the page: the Pi keeps its frames going to the flight controller, with what was in the person's hand let go
// (rtPiLayout rest), for as long as it flies, or seconds at most when given. The program sees the link's age (s.linkAge).
// A page that connects meanwhile takes over its knobs as they are there (rtAdoptKnobs).
// Without it, or at any other time, a quiet link stops the motors after half a second, as ever.
const RT_COVER_MAX = 120;   // [s]
// cover, the same for the ESP32: while one of its own program's values (show) is one of these, a quiet link or slow ticks
// don't stop the motors. Its program sees the link's age (s.linkAge) and comes down by itself. (rt_core.h RT_CTL_COVER;
// the Pi sends it every second, or, without a Pi's program, the page: rtPageCover. An older ESP32 doesn't know it, and
// stops them after half a second, as ever. says: what it does then, for the page's words.)
function rtFcCover(c, show) {
  if (typeof c !== 'object' || Array.isArray(c)) throw new Error('panel: cover is { "show": a name of show, "is": [its values while it flies] }');
  if (!show.includes(c.show)) throw new Error(`panel: cover: show is one of show (${JSON.stringify(c.show)} isn't)`);
  if (!Array.isArray(c.is) || !c.is.length || !c.is.every(v => Number.isInteger(v) && v >= 0 && v < 24)) throw new Error('panel: cover: is lists whole numbers from 0 to 23');
  if (c.says != null && typeof c.says !== 'string') throw new Error('panel: cover: says is what it does then, in words');
  return { show: c.show, is: [...c.is], ...(c.says ? { says: c.says } : {}) };
}
// state: the words for what the program is doing, by one of its values (show): says[0] while that is 0, says[1] for 1 … each a
// word, or [word, "warn" | "bad"]. rights: its values while it gets up by itself after a fall (left out: it can't). The page's Motion tile and the Ground tab show it, in the simulator and on the real one.
function rtStateWords(o, show) {
  if (typeof o !== 'object' || Array.isArray(o) || !show.includes(o.show)) throw new Error('panel: state is { "show": a name of show, "says": [a word for each of its values, from 0] }');
  if (!Array.isArray(o.says) || !o.says.length || !o.says.every(w => typeof w === 'string' || Array.isArray(w) && typeof w[0] === 'string' && ['warn', 'bad', 'good', ''].includes(w[1] ?? ''))) throw new Error('panel: state: says lists words, each "word" or ["word", "warn" or "bad"]');
  if (o.rights != null && !(Array.isArray(o.rights) && o.rights.every(v => Number.isInteger(v) && v >= 0 && v < o.says.length))) throw new Error('panel: state: rights lists the values of says while it gets up by itself');
  return { show: o.show, rights: [...(o.rights || [])], says: o.says.map(w => typeof w === 'string' ? [w, ''] : [w[0], w[1] || '']) };
}
// What it does now, [word, tone], from what tick shows ([[name, value]…]); null: it doesn't say
const rtStateNow = (panel, show) => { const S = panel?.state, v = S && (show || []).find(([n]) => n === S.show); return v ? S.says[Math.round(v[1])] || null : null; };
// It lies there and gets up by itself (state's rights)
const rtRights = (panel, show) => { const S = panel?.state, v = S && (show || []).find(([n]) => n === S.show); return !!v && S.rights.includes(Math.round(v[1])); };
// What RT_CTL_COVER tells it: where in show, and which values (0: no cover)
const rtCoverArg = (at, is) => ((at << 24) | is.reduce((m, v) => m | (1 << v), 0)) >>> 0;
const rtFcCoverArg = panel => panel?.cover ? rtCoverArg(panel.show.indexOf(panel.cover.show), panel.cover.is) : 0;
// What a page tells an ESP32 of it, every second: with a Pi's part the Pi does, and it must be the program that runs there (its id in the telemetry)
function rtPageCover(C, id) { if (!C || C.pi || !C.panel.cover) return 0; C.imageId ??= rtImageId(rtImage(C).img); return C.imageId === (id | 0) ? rtFcCoverArg(C.panel) : 0; }
function rtCover(c, show) {
  if (typeof c !== 'object' || Array.isArray(c)) throw new Error('panel: pi.cover is { "show": a name of pi.show, "is": [its values while it flies], "seconds": how long at most (left out: as long as it flies) }');
  if (!show.includes(c.show)) throw new Error(`panel: pi.cover: show is one of pi.show (${JSON.stringify(c.show)} isn't)`);
  if (!Array.isArray(c.is) || !c.is.length || !c.is.every(v => Number.isInteger(v) && v >= 0 && v < 32)) throw new Error('panel: pi.cover: is lists whole numbers from 0 to 31');
  if (c.seconds != null && !(+c.seconds > 0 && +c.seconds <= RT_COVER_MAX)) throw new Error(`panel: pi.cover: seconds: over 0, to ${RT_COVER_MAX}, or left out: as long as it flies`);
  return { show: c.show, is: c.is.slice(), seconds: c.seconds == null ? 0 : +c.seconds };   // (0: no limit)
}
// The knobs a drone flies with that no page has held for a while (pi_rt.h LAB_PI_KNOBS), taken over into this page's
// (knobs, by name): its switches and sliders are the drone's, so nothing changes as it takes them. False if they
// aren't this panel's.
function rtAdoptKnobs(panel, knobs, values) {
  if (!panel || values.length !== panel.knobs.length) return false;
  panel.knobs.forEach((k, i) => { if (k.kind !== 'button') knobs[k.name] = values[i]; });
  return true;
}
/* ── LiftLab's defaults: the collection it ships, defaults/ ──
   defaults/index.json lists the programs ({ id, name, about }: defaults/programs/ID.json, as the FC lab exports them),
   which of them a new project starts from (starter), the functions a new library and a new pi() start with, and the
   names older versions of the programs used (oldTags). To ship another program: its file, and a line in the index. */
// fresh: asked again, not what came when the page opened (a page open for hours loaded the programs of then)
let rtDefaultsComing = null;
function rtDefaults(fresh = false) {
  if (fresh) rtDefaultsComing = null;
  const get = async f => { const r = await fetch(`defaults/${f}`, { cache: 'no-cache' }); if (!r.ok) throw new Error(`defaults/${f}: ${r.status}`); return r.json(); };
  return rtDefaultsComing ||= get('index.json').then(async ix => ({ ...ix, programs: await Promise.all(ix.programs.map(async p => ({ ...p, project: await get(`programs/${p.id}.json`) }))) }))
    .catch(e => { rtDefaultsComing = null; throw e; });   // (all of them or none; asked again the next time)
}
/* ── a project set back to one of the defaults ── */
const rtText = x => typeof x === 'string' ? x : JSON.stringify(x ?? {});
const rtSame = (a, b) => JSON.stringify(a) === JSON.stringify(b);
// How much of the example the project has: the share of its functions, by name, and of its knobs
function rtLikeness(mine, ex) {
  const share = (a, b) => b.length ? b.filter(n => a.includes(n)).length / b.length : 1, knobs = p => { try { return (JSON.parse(rtText(p.panel)).knobs || []).map(k => k.name); } catch (e) { return []; } };
  return Math.min(share(Object.keys(mine.files), Object.keys(ex.files)), share(knobs(mine), knobs(ex)));
}
// Which of the defaults (rtDefaults' programs) a project looks made from, or null: of those it has most of, the one with
// the least between them both ways. (What the project has and the default lacks counts too: the flight program holds
// nearly all of position-hold-pi.) As near by name, the one with more of its functions as they are: a person's own
// presets are often the same program, changed. Only a suggestion: the person picks.
function rtMadeFrom(mine, programs) {
  const names = p => { let k = []; try { k = JSON.parse(rtText(p.panel)).knobs || []; } catch (e) { /* (no knobs) */ } return [...Object.keys(p.files).map(n => 'f ' + n), ...k.map(x => 'k ' + x.name)]; };
  const a = names(mine), both = p => { const b = names(p); return 2 * b.filter(n => a.includes(n)).length / (a.length + b.length || 1); };
  const same = p => Object.keys(p.files).filter(n => p.files[n] === mine.files[n]).length;
  let best = null, like = [0.3, 0]; for (const d of programs) { const l = [both(d.project), same(d.project)]; if (rtLikeness(mine, d.project) >= 0.6 && (l[0] > like[0] || (l[0] === like[0] && l[1] > like[1]))) { best = d; like = l; } }
  return best;
}
// The jobs a panel lists, as they are written there ([]: none, or it doesn't read)
const rtPanelJobs = panel => { try { const j = (typeof panel === 'string' ? JSON.parse(panel || '{}') : panel || {}).jobs; return Array.isArray(j) ? j.filter(x => x && typeof x === 'object') : []; } catch (e) { return []; } };
// A function's code without its comments and what is in quotes; the functions tick and pi get to, by name.
const rtBare = src => String(src).replace(/\/\*[\s\S]*?\*\/|\/\/[^\n]*|'(?:\\.|[^'\\\n])*'|"(?:\\.|[^"\\\n])*"/g, ' ');
function rtReached(files, more = []) {   // (more: other functions something starts at: the jobs')
  const at = ['tick', 'pi', ...more].filter(n => files[n] != null), seen = new Set(at);
  while (at.length) for (const w of rtBare(files[at.pop()]).match(/(?<![.\w$])[A-Za-z_$][\w$]*(?=\s*\()/g) || []) if (!seen.has(w) && Object.hasOwn(files, w)) { seen.add(w); at.push(w); }
  return seen;
}
// The pilot's controls on the panel (RT_PILOT: Arm, Take off ...) that the program never reads: they'd do nothing and
// nothing would say so. In words, or ''.
function rtDeadWhy(files, panel) {
  const code = [...rtReached(files)].map(n => rtBare(files[n])).join('\n'), dead = (panel?.knobs || []).filter(k => k.pilot && !new RegExp(`\\b${k.name}\\b`).test(code)).map(k => k.label || k.name);
  return dead.length ? `${dead.join(' and ')} ${dead.length > 1 ? 'do' : 'does'} nothing: this program never reads ${dead.length > 1 ? 'them' : 'it'}. In the FC lab, Load a flight program, then send it` : '';
}
// The project set back to a default (ex). keep.values: the constants' values (its calibration, its ESCs, its arming) and
// the knobs' starting values stay. keep.own: functions the default doesn't have stay, but for those of LiftLab's other
// programs (others) that nothing calls any more, and for pi. A constant or a knob the default doesn't have stays while the code uses
// it. Returns { project, functions: those that change, gone: those that go, own: the ones kept beside the default's,
// added, dropped: constants, panel, bench, same: nothing changes }.
function rtResetProject(mine, ex, others = [], keep = { values: true, own: true }) {
  // (pi is an entry, as tick is: it goes with the program it was of, or the Pi would fly on beside another one)
  const files = { ...mine.files, ...ex.files }, left = { ...files }; if (!('pi' in ex.files)) delete left.pi;
  const own = keep.own ? rtPanelJobs(mine.panel).map(j => j.fn).filter(Boolean) : [], before = rtReached(mine.files, own), after = rtReached(left, own);
  const gone = Object.keys(files).filter(n => !(n in ex.files) && (!keep.own || n === 'pi' || before.has(n) && !after.has(n) && others.some(o => o.files[n] === files[n])));
  for (const n of gone) delete files[n];
  const code = Object.values(files).join('\n'), uses = (of, n) => new RegExp(`\\b${of}\\.${n}\\b`).test(code);
  const C0 = JSON.parse(rtText(mine.constants) || '{}'), C1 = JSON.parse(rtText(ex.constants) || '{}'), C = {};
  for (const k in C1) C[k] = keep.values && k in C0 ? C0[k] : C1[k];
  for (const k in C0) if (!(k in C1) && uses('C', k)) C[k] = C0[k];
  const P0 = JSON.parse(rtText(mine.panel) || '{}'), P1 = JSON.parse(rtText(ex.panel) || '{}'), was = keep.values ? Object.fromEntries((P0.knobs || []).map(k => [k.name, k])) : {};
  const knobs = (P1.knobs || []).map(k => { const m = was[k.name]; return m && m.value !== undefined && m.value !== k.value && (m.kind || 'slider') === (k.kind || 'slider') && m.from === k.from ? { ...k, value: m.value }
    // (a constant that is a slider now: its value goes on as the slider's)
    : keep.values && !m && !(k.name in C1) && k.name in C0 && (k.kind || 'slider') === 'slider' && !k.from && Number.isFinite(C0[k.name]) ? { ...k, value: Math.min(k.max ?? 1, Math.max(k.min ?? 0, C0[k.name])) } : k; });
  for (const k of P0.knobs || []) if (!knobs.some(x => x.name === k.name) && uses('knobs', k.name)) knobs.push(k);
  // the tags: the default's, and the project's own where its own knobs and constants were
  const tags = (P1.tags || []).map(t => ({ ...t })), known = new Set(tags.flatMap(t => Object.keys(Array.isArray(t.constants) ? Object.fromEntries(t.constants.map(n => [n, 1])) : t.constants || {})));
  for (const t of P0.tags || []) {
    const own = Object.entries(Array.isArray(t.constants) ? Object.fromEntries(t.constants.map(n => [n, ''])) : t.constants || {}).filter(([n]) => n in C && !known.has(n));
    if (!own.length && !knobs.some(k => k.tag === t.name)) continue;
    let to = tags.find(x => x.name === t.name); if (!to) tags.push(to = { ...t, constants: {} });
    if (own.length) to.constants = { ...(Array.isArray(to.constants) ? Object.fromEntries(to.constants.map(n => [n, ''])) : to.constants), ...Object.fromEntries(own) };
  }
  // (the jobs: the person's own go on beside the default's, with their functions)
  const theirs = P1.jobs || [], jobs = [...theirs, ...(keep.own ? P0.jobs || [] : []).filter(j => !theirs.some(t => t.name === j.name))];
  const panel = rtSame(knobs, P1.knobs) && rtSame(tags, P1.tags || []) && jobs.length === theirs.length ? rtText(ex.panel) : JSON.stringify({ ...P1, ...(tags.length ? { tags } : {}), knobs, ...(jobs.length ? { jobs } : {}) }, null, 2) + '\n';
  const constants = rtSame(C, C0) ? rtText(mine.constants) : rtSame(C, C1) ? rtText(ex.constants) : JSON.stringify(C, null, 2) + '\n';
  const r = { project: { ...mine, files, panel, constants, ...(!keep.values && ex.bench != null ? { bench: ex.bench } : {}) },
    functions: Object.keys(ex.files).filter(n => mine.files[n] !== ex.files[n]), gone, own: Object.keys(files).filter(n => !(n in ex.files)),
    added: Object.keys(C).filter(k => !(k in C0)), dropped: Object.keys(C0).filter(k => !(k in C)), values: Object.keys(C).filter(k => k in C0 && !rtSame(C[k], C0[k])),
    panel: !rtSame(JSON.parse(panel), P0), bench: !keep.values && ex.bench != null && rtText(ex.bench) !== rtText(mine.bench) };
  return { ...r, same: !r.panel && !r.bench && !['functions', 'gone', 'added', 'dropped', 'values'].some(k => r[k].length) };
}
// Why a panel's knobs don't get through this Pi's dfb_pi (lab_tap.h 'i' flag 16; before 2026-12-10 it dropped a knob frame
// over 200 bytes, so a program with more than 49 knobs never ran), or ''. info: what the Pi said of itself, null: nothing yet
const rtKnobCapWhy = (panel, info) => panel && info && panel.knobs.length > 49 && !(info.flags & 16) ? `the panel has ${panel.knobs.length} controls, and the Pi's software passes 49 on: the program wouldn't run. First ${RT_PI_UPDATE}, then send again` : '';
// What the drone does when this page goes quiet, for the page's words; and why a Pi too old for cover doesn't do it
const rtQuiet = panel => panel?.pi?.cover ? 'flying, it hovers where it is until a page connects again; on the ground, or on the manual throttle, its motors stop within a second'
  : panel?.cover && panel.slow === false ? `${panel.cover.says || 'its program goes on by itself'}; after ${RT_COVER_MAX / 60} minutes its motors stop` : 'the runtime panics within half a second and the motors stop';
const rtCoverWhy = (panel, flags) => panel?.pi?.cover && !(flags & (panel.pi.cover.seconds ? 4 : 8)) ? 'the Pi\'s software is too old for a program to go on without the page: if the link goes quiet for half a second, the motors stop, in flight too. To change that, ' + RT_PI_UPDATE : '';
// The existing hover projects show roll and pitch in degrees. Custom panels can name other fields or use radians.
function rtShownAttitude(show, mapping = null) {
  const fields = Object.fromEntries(show);
  if (mapping?.when && fields[mapping.when.show] !== mapping.when.is) return undefined;
  const { roll = 'roll', pitch = 'pitch', yaw = 'yaw', units = 'deg' } = mapping || {};
  const scale = units === 'rad' ? 180 / Math.PI : 1;
  if (!Number.isFinite(fields[roll]) || !Number.isFinite(fields[pitch])) return undefined;
  const result = { roll: fields[roll] * scale, pitch: fields[pitch] * scale };
  if ((!mapping || mapping.yaw != null) && Number.isFinite(fields[yaw])) result.yaw = fields[yaw] * scale;
  return result;
}
// Where the program wants the drone, and where it thinks it is: what the gauges need and the names the flight programs
// show it by (the panel's goals: other names). Forward and left in the drone's own axes; headings + right.
const RT_GOALS = {
  hold: 'holdState',                                  // its position hold: RT_HOLD's number
  forward: 'forwardM', left: 'leftM',                 // how far it thinks it is off its spot [m]
  speedForward: 'speedFwd', speedLeft: 'speedLeft',   // how fast it thinks it goes [m/s]
  spotForward: 'moveFwd', spotRight: 'moveRight',     // how fast the spot itself is moved [m/s]
  sure: 'holdSure',                                   // how sure it is of all that (1: fully, 0: it lets go of its place)
  quality: 'flowQuality', range: 'flowRange',         // what the camera sees (0 to 1), the rangefinder's reading with it [m]
  roll: 'rollGoal', pitch: 'pitchGoal',               // the lean asked for [deg], as attitude
  heightNow: 'height', height: 'heightGoal',          // [m], both from the same floor
  headingNow: 'heading', heading: 'headingGoal',      // [deg], both from the same start
  mapX: 'mapX', mapY: 'mapY', above: 'aboveStart',    // where it is from where it lifted off [m]: ahead and left as it faced then, up
  floor: 'floorAt', near: 'floorNear', seen: 'floorSeen',   // the floor under it and the highest near it, from there too [m]; 1: the rangefinder sees it
};
const RT_HOLD = ['Off', 'Waiting', 'Holding', 'Lost', 'Camera turned'];   // (4: mounted otherwise than the design says, so it won't hold by it)
// Whether a panel's program holds a place: there is a spot to draw
const rtHoldsPlace = panel => { const has = k => { const n = panel?.goals?.[k] ?? RT_GOALS[k]; return !!panel && (panel.show.includes(n) || !!panel.pi?.show.includes(n)); }; return has('forward') && has('left'); };
// show: what tick shows, [[name, value]…]; pi: { show, out }, the Pi program's values in the panel's order (null: not
// heard, or it doesn't run). → { hold, place: { forward, left }, speed: { forward, left }, spot: { forward, left },
// sure, quality, range, lean: { roll, pitch }, climb (the height wanted less its own) and height, turn (the heading wanted
// less its own), map: { x, y, above, floor, near, seen, yaw } }, each only when known. The place means nothing unless it holds (hold 2, or it doesn't say).
function rtGoals(panel, show, pi) {
  const v = new Map(show || []); if (pi) panel.pi.show.forEach((n, i) => v.set(n, pi.show[i]));
  const at = k => { const x = v.get(panel.goals?.[k] ?? RT_GOALS[k]); return Number.isFinite(x) ? x : undefined; };
  const pair = (a, b) => a !== undefined && b !== undefined, G = {};
  const set = (k, x) => { if (x !== undefined) G[k] = x; };
  set('hold', at('hold')); set('quality', at('quality')); set('range', at('range')); set('height', at('heightNow')); set('knows', at('sure'));
  const holds = G.hold === undefined || G.hold === 2;
  if (holds && pair(at('forward'), at('left'))) {
    G.place = { forward: at('forward'), left: at('left') };
    if (pair(at('speedForward'), at('speedLeft'))) G.speed = { forward: at('speedForward'), left: at('speedLeft') };
    set('sure', at('sure'));
    if (pair(at('spotForward'), at('spotRight'))) G.spot = { forward: at('spotForward'), left: -at('spotRight') };
  }
  if (pair(at('mapX'), at('mapY'))) {   // (one that stays on the ground needn't say how high it is, nor where the floor is: it stands on it)
    const above = at('above') ?? 0, floor = at('floor') ?? above;
    G.map = { x: at('mapX'), y: at('mapY'), above, floor, near: at('near') ?? floor, seen: at('seen') ?? 1 };
    if (at('headingNow') !== undefined) G.map.yaw = -at('headingNow');
    if (G.hold === undefined && !G.speed && at('speedForward') !== undefined) G.speed = { forward: at('speedForward'), left: at('speedLeft') ?? 0 };
  }
  if (pair(at('roll'), at('pitch'))) G.lean = { roll: at('roll'), pitch: at('pitch') };
  else if (pi && G.hold === 2) {   // (a flight program from before it showed the lean: what its Pi asks for; holding, the sticks add nothing)
    const set = n => pi.out[panel.piKnobs.findIndex(k => k.name === n)], deg = x => Math.asin(Math.max(-1, Math.min(1, x))) * 180 / Math.PI, r = set('leanRoll'), p = set('leanPitch');
    if (Number.isFinite(r) && Number.isFinite(p)) G.lean = { roll: deg(r), pitch: deg(p) };
  }
  if (pair(at('height'), at('heightNow'))) G.climb = at('height') - at('heightNow');
  if (pair(at('heading'), at('headingNow'))) G.turn = at('heading') - at('headingNow');
  return G;
}
// The design's own devices (a sensor type with outputs of its own: types.js), as tick gets them: s.dev.<name>, each
// null until it has a reading. [{ name, outputs: [[key, size]…] }], in the parts' order. In LiftLab, the design's
// (sensor-models.js rtDesignDevices); in the FC lab, LiftLab's (fc-lab-host.js liftlabLab.devices).
const RT_S_N = 33, RT_SIN_MAX = 128, RT_DEV_MAX = RT_SIN_MAX - RT_S_N;   // (rt_core.h: s's floats, the room left for s.dev)
const rtHostSays = what => { try { const L = typeof window !== 'undefined' && window.parent !== window ? window.parent.liftlabLab : null; return L && L[what] ? L[what]() : []; } catch (e) { return []; } };
const rtDevicesNow = () => typeof rtDesignDevices === 'function' ? rtDesignDevices() : rtHostSays('devices');
// And its outputs, in tick's order, for the reference: [{ name, unit, lo, hi, zero, rest: what zero is }]
// (software.js rtDesignOutputs)
const rtOutputsNow = () => typeof rtDesignOutputs === 'function' ? rtDesignOutputs() : rtHostSays('outputs');
function rtDevSig(devs) {
  const { num, rec, opt, arr } = RT;
  return rec(Object.fromEntries(devs.map(d => [d.name, opt(rec(Object.fromEntries(d.outputs.map(([k, n]) => [k, n > 1 ? arr(num, n) : num]))))])));
}
// What a program is given to read the design's motors by their outputs (0: the first), whatever they are called: how far one
// has turned, how fast it turns. null: it has no encoder, or doesn't answer. (at: the output a device is on)
const RT_MOTOR_READS = { motorAngle: 'angle', motorSpeed: 'speed' };
const rtMotorReads = devs => Object.fromEntries(Object.entries(RT_MOTOR_READS).map(([fn, says]) => [fn, `(s, i) => { let v = 0; let is = 0; ${devs.filter(d => d.at >= 0 && d.outputs.some(([k]) => k === says))
  .map(d => `if (i === ${d.at} && s.dev.${d.name} != null) { v = s.dev.${d.name}.${says}; is = 1; }`).join(' ')} return is > 0 ? v : null; }`]));   // (one way out: each `return` is copied into a loop that calls this)
const rtDevFloats = devs => devs.reduce((n, d) => n + 1 + d.outputs.reduce((m, [, k]) => m + k, 0), 0);
// tick's signature for a panel.
function rtSig(panel, withFlow = false, devs = null) {
  const { num, list, rec, state } = RT;
  const sensors = Object.fromEntries(RT_S_FIELDS);
  if (devs) withFlow = true;   // (s.dev comes after the flow, as the runtime lays them out)
  if (withFlow) sensors.flow = RT.opt(rec({ stamp: num, rate: RT.arr(num, 2), gyro: RT.arr(num, 3), offset: RT.arr(num, 3), range: num, quality: num }));
  if (devs) sensors.dev = rtDevSig(devs);
  const knobs = rec(Object.fromEntries(panel.knobs.map(k => [k.name, num])));
  const show = rec(Object.fromEntries(panel.show.map(n => [n, num])));
  return { names: ['st', 's', 'knobs', 'dt'], args: [state(), rec(sensors), knobs, num],
           ret: rec({ out: list(num, RT_OUT_MAX), show, panic: num }) };
}
// pi's signature: pi(st, s, knobs, dt) → { out: the knobs it sets, in the panel's order; show; panic } (rt_core.h
// RT_PI_S_BASE: s's floats in this order, then the flight controller's show values).
// more: with what came later, for a program that reads it: after the show values, whose room is then whole, so that a
// runtime can tell them apart by their size. 1: zoom, fix, tile; 2: near as well (runner/nav/near_core.h).
function rtPiSig(panel, more = 0) {
  const { num, list, rec, state, arr, opt } = RT, V3 = arr(num, 3), spare = RT_SHOW_MAX - panel.show.length;
  const flow = opt(rec({ rate: arr(num, 2), range: num, quality: num, offset: V3, age: num, fresh: num }));
  const fc = rec({ age: num, panic: num, running: num, gyro: V3, acc: V3, show: rec(Object.fromEntries(panel.show.map(n => [n, num]))) });
  const sensors = rec({ t: num, linkAge: num, panic: num, flow, range: opt(num), fc,
    ...(more ? { ...(spare ? { spare: arr(num, spare) } : {}), zoom: opt(num), fix: opt(rec({ x: num, y: num, z: num, sure: num })), tile: opt(rec({ x: num, y: num, z: num })) } : {}),
    ...(more > 1 ? { near: opt(rec({ age: num, free: arr(num, 16), solid: arr(num, 16), nearest: num, nearF: num, nearL: num, body: num, way: num, goF: num, goL: num, left: num, look: num })) } : {}) });
  const knobs = rec(Object.fromEntries(panel.knobs.map(k => [k.name, num])));
  const show = rec(Object.fromEntries(panel.pi.show.map(n => [n, num])));
  return { names: ['st', 's', 'knobs', 'dt'], args: [state(), sensors, knobs, num], ret: rec({ out: list(num, rtPiOutList(panel)), show, panic: num }) };
}
const RT_PI_S_BASE = 24, RT_PI_S_MORE = 11, RT_PI_S_NEAR = 43;   // (rt_core.h)
function rtPiSampleS(panel) {
  return { t: 1, linkAge: 0.05, panic: 0, flow: { rate: [0.01, -0.02], range: 0.6, quality: 0.9, offset: [0, 0, -0.02], age: 0.01, fresh: 1 }, range: 0.6,
           fc: { age: 0.01, panic: 0, running: 1, gyro: [0.001, -0.002, 0.0005], acc: [0.05, -0.03, 9.79], show: Object.fromEntries(panel.show.map(n => [n, 0])) },
           spare: new Array(RT_SHOW_MAX - panel.show.length).fill(0), zoom: 0.01, fix: null, tile: null,
           near: { age: 0.2, free: new Array(16).fill(1.5), solid: new Array(16).fill(4), nearest: 1.8, nearF: 1, nearL: 0, body: 0.3, way: 0, goF: 0, goL: 0, left: 0, look: 0 } };
}
// What the Pi needs to run it (lab_tap.h 'g' to the Pi): its rate, and the knobs it sets: where each is among the
// flight controller's knobs, its value while the Pi's program isn't running, its limits.
function rtPiLayout(panel) {
  return { hz: panel.pi.hz, nKnobs: panel.knobs.length,
           sets: panel.knobs.map((k, i) => ({ k, i })).filter(x => x.k.from === 'pi').map(({ k, i }) => ({ name: k.name, index: i, safe: k.value, lo: k.min, hi: k.max })),
           cover: panel.pi.cover ? { at: panel.pi.show.indexOf(panel.pi.cover.show), is: panel.pi.cover.is, seconds: panel.pi.cover.seconds, rest: rtPiRest(panel) } : null,
           ...(panel.cover ? { fc: { at: panel.show.indexOf(panel.cover.show), is: panel.cover.is } } : {}) };
}
// The knobs that are in the person's hand, let go: the sticks that spring back in their middle, the buttons up, the
// motor test off. The switches, the settings and the throttle stay as they were.
function rtPiRest(panel) {
  return panel.knobs.map((k, i) => ({ k, i })).filter(({ k }) => k.kind === 'button' || k.test || (k.stick && k.stick !== 'throttle'))
    .map(({ k, i }) => ({ name: k.name, index: i, value: k.kind === 'button' ? 0 : k.test ? k.min : (k.min + k.max) / 2 }));
}
// That as the Pi reads it (pi_rt.h PI_RT_LAYOUT): a dfb_pi from before cover reads the first part and ignores the rest.
function rtPiLayoutBytes(L) {
  const c = L.cover, n = 12 + 16 * L.sets.length, dv = new DataView(new ArrayBuffer(n + (c ? 16 + 8 * c.rest.length + (L.fc ? 4 : 0) : 0)));
  dv.setFloat32(0, L.hz, true); dv.setUint32(4, L.nKnobs, true); dv.setUint32(8, L.sets.length, true);
  L.sets.forEach((x, i) => { dv.setUint32(12 + 16 * i, x.index, true); dv.setFloat32(16 + 16 * i, x.safe, true); dv.setFloat32(20 + 16 * i, x.lo, true); dv.setFloat32(24 + 16 * i, x.hi, true); });
  if (c) {
    dv.setFloat32(n, c.seconds, true); dv.setUint32(n + 4, c.at, true); dv.setUint32(n + 8, c.is.reduce((m, v) => (m | (1 << v)) >>> 0, 0), true); dv.setUint32(n + 12, c.rest.length, true);
    c.rest.forEach((x, i) => { dv.setUint32(n + 16 + 8 * i, x.index, true); dv.setFloat32(n + 20 + 8 * i, x.value, true); });
    if (L.fc) dv.setUint32(n + 16 + 8 * c.rest.length, rtCoverArg(L.fc.at, L.fc.is), true);
  }
  return new Uint8Array(dv.buffer);
}
// The sizes the C runtime checks: floats of s, of the knobs, of the result (and where its parts are in it).
function rtLayout(panel, withFlow = false, devs = null) {
  const sig = rtSig(panel, withFlow, devs);
  return { s: tsize(sig.args[1]), knobs: tsize(sig.args[2]), ret: tsize(sig.ret), outAt: 0, showAt: 1 + RT_OUT_MAX, panicAt: 1 + RT_OUT_MAX + panel.show.length };
}
// A still drone on a bench, for the image's self-test.
function rtSampleS(devs = null) {
  return { t: 1, gyro: [0.001, -0.002, 0.0005], acc: [0.05, -0.03, 9.79], imuOk: 1, mag: null, baro: 12.5, baroNew: 0, range: null,
           vbatt: 11.8, panic: 0, linkAge: 0.05, outputs: 4, flow: null, ...(devs ? { dev: Object.fromEntries(devs.map(d => [d.name, null])) } : {}) };
}

// Compile a project: { files: { tick: src, name: src, … }, panel, constants }. opts.debug (default true): log(),
// trace() and the calls' marks are in it. Returns { P, panel, layout, errors: [{ file, line, reason }], sites }.
function rtCompile(project, opts = {}) {
  const errors = [];
  let panel;
  try { panel = rtPanel(project.panel); } catch (e) { return { errors: [{ file: 'panel', line: null, reason: e.message }] }; }
  let constants = project.constants;
  try { if (typeof constants === 'string') constants = JSON.parse(constants || '{}'); } catch (e) { return { errors: [{ file: 'constants', line: null, reason: 'not JSON: ' + e.message }] }; }
  if (panel.knobs.some(k => k.with)) panel = rtPanel(project.panel, constants || {});
  const files = { ...project.files }; panel.slow = files.pi != null;
  if (!files.tick) return { errors: [{ file: 'tick', line: null, reason: 'there is no tick: the runtime calls tick(st, s, knobs, dt)' }] };
  for (const name of Object.keys(files)) {
    if (name === 'tick' || name === 'pi') continue;
    if (!RT_NAME.test(name)) errors.push({ file: name, line: null, reason: `${name} isn't a plain name` });
    else if (RT_RESERVED.has(name)) errors.push({ file: name, line: null, reason: `${name} is taken (the runtime or the library has it)` });
  }
  if (errors.length) return { errors };
  const helpers = { ...files }; delete helpers.tick; delete helpers.pi;
  const debug = opts.debug !== false, code = Object.values(files).join('\n'), given = () => opts.devices || rtDevicesNow();
  const reads = Object.keys(RT_MOTOR_READS).some(n => new RegExp(`\\b${n}\\s*\\(`).test(code)) ? { ...RN_HELPERS, ...rtMotorReads(given()) } : undefined;   // (a function of the program's own by that name goes first)
  // Keep old images uploadable to old firmware. Retry with the extended ABI when a function reads flow.
  const compile = (withFlow, devs) => rnCompileAll({ tick: files.tick }, { tick: rtSig(panel, withFlow, devs) }, { files: helpers, helpers: reads, consts: { C: constants || {}, OFF: RT_OFF }, debug });
  // s as the oldest runtime that runs it takes it: the flow when it reads the flow, the devices when it reads s.dev
  const lacks = (P, f) => Object.values(P.errors).some(msg => msg.includes(`No field "${f}"`));
  let P = compile(false, null), withFlow = lacks(P, 'flow'), devs = null;
  if (withFlow) P = compile(true, null);
  if (lacks(P, 'dev')) {
    devs = given();
    const n = rtDevFloats(devs);
    if (!devs.length) return { errors: [{ file: 'tick', line: null, reason: 's.dev: the design has no devices of its own (a sensor type with its own outputs)' }], panel };
    if (n > RT_DEV_MAX) return { errors: [{ file: 'tick', line: null, reason: `s.dev: the design's devices give ${n} numbers, and the runtime takes ${RT_DEV_MAX}` }], panel };
    withFlow = true; P = compile(true, devs);
  }
  for (const [key, msg] of Object.entries(P.errors)) {
    const w = P.where[key] || {};
    errors.push({ file: w.file || key, line: w.line ?? null, reason: w.reason || msg });
  }
  if (errors.length) return { errors, panel };
  try { rnVerify(P); } catch (e) { return { errors: [{ file: 'tick', line: null, reason: e.message }], panel }; }
  if (P.arenaSize > RT_ARENA_MAX) return { errors: [{ file: 'tick', line: null, reason: `the program needs ${P.arenaSize} numbers of memory; an ESP32's runtime has room for ${RT_ARENA_MAX} at most (fewer or shorter lists)` }], panel };
  if (P.code.length > RT_CODE_MAX) return { errors: [{ file: 'tick', line: null, reason: `the program is ${P.code.length} words of steps; an ESP32's runtime takes ${RT_CODE_MAX} at most (a function called in many places is copied into each)` }], panel };
  const out = { P, panel, constants: constants || {}, layout: rtLayout(panel, withFlow, devs), devs, errors: [], sites: P.sites, debug };
  if (files.pi != null) {   // the Pi's program: the same functions, its own entry
    const pi = more => rnCompileAll({ pi: files.pi }, { pi: rtPiSig(panel, more) }, { files: helpers, consts: { C: constants || {} }, debug });
    let Q = pi(0); if (['zoom', 'fix', 'tile', 'near'].some(f => lacks(Q, f))) Q = pi(1); if (lacks(Q, 'near')) Q = pi(2);   // (as the oldest Pi that runs it takes it)
    for (const [key, msg] of Object.entries(Q.errors)) { const w = Q.where[key] || {}; errors.push({ file: w.file || key, line: w.line ?? null, reason: w.reason || msg }); }
    if (errors.length) return { errors, panel };
    try { rnVerify(Q); } catch (e) { return { errors: [{ file: 'pi', line: null, reason: e.message }], panel }; }
    if (Q.arenaSize > RT_PI_ARENA_MAX) return { errors: [{ file: 'pi', line: null, reason: `the Pi's program needs ${Q.arenaSize} numbers of memory; the Pi's runtime has room for ${RT_PI_ARENA_MAX}` }], panel };
    if (Q.code.length > RT_PI_CODE_MAX) return { errors: [{ file: 'pi', line: null, reason: `the Pi's program is ${Q.code.length} words of steps; the Pi's runtime takes ${RT_PI_CODE_MAX}` }], panel };
    out.pi = { P: Q, sites: Q.sites, layout: rtPiLayout(panel) };
  }
  // (its jobs, when somebody asks: one that doesn't compile is no reason for the program not to run)
  let jobs = null; Object.defineProperty(out, 'jobs', { get: () => jobs ||= typeof rtJobsCompile === 'function' ? rtJobsCompile({ files }, panel, constants, debug) : [] });
  return out;
}
// The knobs a self-test runs with: the sliders in the middle, the rest off. Not where the panel starts them: a slider
// saved somewhere else (the Save beside it) must not make it another program for the drone.
const rtTestKnobs = panel => Object.fromEntries(panel.knobs.map(k => [k.name, k.kind === 'slider' ? (k.min + k.max) / 2 : 0]));
// The Pi's image: its program and a self-test of pi.
function rtPiImage(C, opts = {}) {
  const P = C.pi.P, knobs = rtTestKnobs(C.panel);
  let tests = [];
  // (its self-test may be bigger than the ESP32's: the Pi's image has room for it)
  try { tests = rnMakeTests(P, [{ key: 'pi', args: [{}, rtPiSampleS(C.panel), knobs, 1 / C.panel.pi.hz] }], opts.maxFloats || 1200); } catch (e) { tests = []; }
  let img = rnImage(P, { keys: ['pi'], tests, packState: RT_STATE_MAX });
  // (a program that fits without its self-test goes without it)
  if (img.length > RT_PI_IMG_MAX && tests.length) { tests = []; img = rnImage(P, { keys: ['pi'], tests, packState: RT_STATE_MAX }); }
  return { img, bytes: img.length, words: P.code.length, tooBig: img.length > RT_PI_IMG_MAX, steps: P.fns.pi.maxSteps, tests: tests.length };
}
// A program's id, as the runtime reckons it from the image it loads (rt_core.c rt_image_id): its FNV-1a hash folded to
// 24 bits, never 0. The ESP32 reports its program's (telemetry PROG), so a page can tell whether it is the design's.
function rtImageId(img) {
  let h = 0x811c9dc5;
  for (let i = 0; i < img.length; i++) h = Math.imul(h ^ img[i], 16777619) >>> 0;
  h = ((h >>> 24) ^ (h & 0xffffff)) >>> 0;
  return h || 1;
}
// The size a board's status line says it takes ("runtime size: 7168 words of steps, 2048 numbers of memory,
// 40960-byte images; 64 knobs; …"; a firmware from before the knob count took 32), or null if s isn't that line.
function rtSizeFrom(s) {
  const m = /^runtime size: (\d+) words of steps, (\d+) numbers of memory, (\d+)-byte images(?:; (\d+) knobs)?/.exec(s);
  const d = /; drivers (\d+)-byte images, (\d+) numbers/.exec(s), o = /; motors (\d+)-byte images, (\d+) numbers/.exec(s);   // (firmware that runs drivers in code: drv_core.h; motors on a bus: mot_core.h)
  return m ? { code: +m[1], arena: +m[2], img: +m[3], knobs: m[4] ? +m[4] : 32, drivers: d ? +d[1] : 0, driverArena: d ? +d[2] : 0, motors: o ? +o[1] : 0, motorArena: o ? +o[2] : 0 } : null;
}
// The ESP32's light sleep as the Pi says it (runner/pi/esp_sleep.h 'Z'; b: the message): its state, for how long [s],
// the setting; null if b isn't one. sleeping: it isn't heard, and wakes by itself for whatever is sent.
const RT_SLEEP = ['not heard', 'awake', 'falling asleep', 'asleep', 'waking'];
function rtSleepFrom(b) {
  if (b[0] !== 0x5A || b[1] !== 1 || b.length < 16) return null;
  const dv = new DataView(b.buffer, b.byteOffset, b.length), fl = dv.getUint32(12, true);
  return { state: RT_SLEEP[b[2]] || RT_SLEEP[0], sleeping: b[2] >= 2 && b[2] <= 4, auto: !!b[3], after: dv.getUint32(4, true), for: dv.getFloat32(8, true), old: !!(fl & 1), why: new TextDecoder().decode(b.subarray(16)) };
}
const rtSleepMsg = (op, v = 0) => { const b = new Uint8Array(8); b[0] = 0x7A; b[1] = op; new DataView(b.buffer).setUint32(4, v, true); return b; };   // ('z': 1 auto-sleep, 2 after v s, 3 sleep, 4 wake)
// Why a compiled program (C, its image im) is too big for a board that takes size (rtSizeFrom; null: it hasn't said,
// as a firmware from before the sizes didn't: RT_SIZE_OLD), or '' if it fits.
function rtTooBig(C, im, size) {
  const z = size || RT_SIZE_OLD, P = C.P, over = [];
  if (P.code.length > z.code) over.push(`${P.code.length} words of steps (it takes ${z.code})`);
  if (P.arenaSize > z.arena) over.push(`${P.arenaSize} numbers of memory (it takes ${z.arena})`);
  if (im.bytes > z.img) over.push(`a ${im.bytes}-byte image (it takes ${z.img})`);
  if (C.panel && C.panel.knobs.length > (z.knobs || 32)) over.push(`${C.panel.knobs.length} knobs (it takes ${z.knobs || 32})`);
  if (!over.length) return '';
  return `the program is too big for this ESP32: ${over.join(', ')}` + (size ? (size.knobs < RT_KNOB_MAX && C.panel && C.panel.knobs.length > size.knobs ? `. Flash the new firmware for up to ${RT_KNOB_MAX} knobs` : '') :
    `. It hasn't said how big a program it takes: its firmware is older (programs up to ${RT_SIZE_OLD.code} words, ${RT_SIZE_OLD.knobs} knobs) or hasn't answered yet; flash the new firmware for up to ${RT_SIZES[0].code} words and ${RT_KNOB_MAX} knobs on an ESP32-S3`);
}
// The image for the ESP32: the program and a self-test of tick on a still drone (if tick runs on it).
function rtImage(C, opts = {}) {
  const P = C.P, knobs = rtTestKnobs(C.panel);
  let tests = [];
  try { tests = rnMakeTests(P, [{ key: 'tick', args: [{}, rtSampleS(C.devs), knobs, 0.001] }], opts.maxFloats || 600); } catch (e) { tests = []; }
  const img = rnImage(P, { keys: ['tick'], tests, packState: RT_STATE_MAX });
  return { img, bytes: img.length, tooBig: img.length > RT_IMG_MAX, steps: P.fns.tick.maxSteps, tests: tests.length };
}

// What goes to the ESP32: the program's image, then the design's drivers in code if it has any, its sensors'
// (sensor-drivers.js) and its motors' on a bus (motor-drivers.js), each part with its size and its mark after it:
// [program][sensors][u32 bytes][u32 "DRV1"][motors][u32 bytes][u32 "MOT1"] (runner/fc/drv_core.h drv_split). null: none.
const RT_DRV_MAGIC = 0x31565244, RT_MOT_MAGIC = 0x31544F4D;
function rtUpload(img, drv, mot) {
  const parts = [[drv, RT_DRV_MAGIC], [mot, RT_MOT_MAGIC]].filter(([p]) => p && p.length); if (!parts.length) return img;
  const out = new Uint8Array(parts.reduce((n, [p]) => n + p.length + 8, img.length)), dv = new DataView(out.buffer); let at = img.length; out.set(img, 0);
  for (const [p, mark] of parts) { out.set(p, at); at += p.length; dv.setUint32(at, p.length, true); dv.setUint32(at + 4, mark, true); at += 8; }
  return out;
}
// Why the ESP32 can't take these drivers (its size: rtSizeFrom; null: it hasn't said; power: a power monitor's is among them, which
// a firmware from before the motors' drivers doesn't know), or ''
function rtDriversWhy(drv, size, power = false) {
  if (!drv || !drv.length) return '';
  if (!size || !size.drivers) return 'the drone\'s sensors have drivers in code, and this ESP32\'s firmware is older: it takes none (flash the new firmware)';
  if (power && !size.motors) return 'the power monitor\'s driver is in code, and this ESP32\'s firmware is older: it can\'t run it (flash the new firmware, or pick the monitor\'s other driver)';
  if (drv.length > size.drivers) return `the drivers in code are ${drv.length} bytes; this ESP32 takes ${size.drivers}`;
  return '';
}
// Why the ESP32 can't take these motors' drivers, or this program (C) with them, or ''. A firmware from before them drives
// no bridge and no bus, and takes OFF for the longest pulse.
function rtMotorsWhy(mot, size, C) {
  const old = !size || !size.motors, off = old && !!C && C.P.constData.includes(Math.fround(RT_OFF));
  if ((!mot || !mot.length) && !off) return '';
  if (old) return (off ? 'the program lets a motor go (OFF)' : 'the design has motors on a bus') + ', and this ESP32\'s firmware is older: it can\'t (flash the new firmware)';
  return mot && mot.length > size.motors ? `the motors' drivers are ${mot.length} bytes; this ESP32 takes ${size.motors}` : '';
}
// All that goes to the ESP32 for a program (C; img: its image) with the drivers its design has (dv, mt: rtDriversImage's and
// rtMotorsImage's): { up, why }. why: what stops it, or ''. size: rtSizeFrom; null: the board hasn't said, and only a program
// that fits an older firmware goes, or any with tryIt: then the board's own answer decides.
function rtPacked(C, img, dv, mt, size, tryIt = false) {
  const bad = dv.errors[0] || mt.errors[0]; if (bad) return { up: null, why: bad.file + ': ' + bad.reason };
  const up = rtUpload(img, dv.img, mt.img);
  return { up, why: (size || !tryIt ? rtTooBig(C, { bytes: up.length }, size) : '') || rtDriversWhy(dv.img, size, dv.power) || rtMotorsWhy(mt.img, size, C) };
}
// The Pi's program on the step runner (js/rn-vm.js), with the runtime's checks (rt_core.c run): LiftLab's simulator
// runs it so (the IDE's bench has its own, with breakpoints: js/fc-bench.js BenchRun). run(s floats, knobs, dt) →
// { out, show, panic, logs: [{ site, floats }] } or { error }.
function rtPiRunner(C) {
  const P = C.pi.P, f = P.fns.pi, nShow = C.panel.pi.show.length, L = rtPiOutList(C.panel);
  let A = rnArena(P), logs = [];
  P.dbg = (kind, site, A2, tbl, n) => { if (kind !== 'log') return; const v = []; for (let k = 0; k < n / 2; k++) { const a = A2[tbl + 2 * k], m = A2[tbl + 2 * k + 1]; for (let j = 0; j < m; j++) v.push(A2[a + j]); } logs.push({ site, floats: Float32Array.from(v) }); };
  return {
    restart() { A = rnArena(P); },
    run(s, knobs, dt) {
      A.set(s.slice(0, tsize(f.args[1].t)), f.args[1].addr);
      const nk = tsize(f.args[2].t); for (let i = 0; i < nk; i++) A[f.args[2].addr + i] = knobs[i] ?? 0;
      A[f.args[3].addr] = dt; logs = [];
      try { rnRun(P, A, 'pi'); } catch (e) { return { error: e.message, logs }; }
      const ra = f.ret.addr, len = A[ra];
      if (!(len >= 0) || len > L) return { error: 'out has more values than outputs', logs };
      const out = Array.from(A.subarray(ra + 1, ra + 1 + len));
      if (out.some(x => !Number.isFinite(x))) return { error: 'an output that isn\'t a finite number', logs };
      const show = Array.from(A.subarray(ra + 1 + L, ra + 1 + L + nShow)), panic = A[ra + 1 + L + nShow];
      if (!Number.isFinite(panic)) return { error: 'panic isn\'t a number', logs };
      return { out, show, panic: panic !== 0, logs };
    },
  };
}

/* ── what a function of a project can use (the FC lab's reference, the AI agent's get_program_context) ── */
// A function file's parameters (null: no function by that name in it), its first comment, the functions that call it
const rtFnSig = (name, src) => { const m = (src || '').match(new RegExp(`function\\s+${name}\\s*\\(([^)]*)\\)`)); return m ? m[1].split(',').map(x => x.trim()).filter(Boolean) : null; };
const rtFnAbout = src => { const L = (src || '').split('\n'), i = L.findIndex(l => /^\s*\/\//.test(l)); if (i < 0) return ''; const out = []; for (let j = i; j < L.length && /^\s*\/\//.test(L[j]); j++) out.push(L[j].replace(/^\s*\/\/\s?/, '')); return out.join(' ').trim(); };
const rtCallsIn = (src, names) => names.filter(n => new RegExp(`\\b${n}\\s*\\(`).test((src || '').replace(/\/\/.*$/gm, '')));
// Which computer runs each of the project's functions: what tick reaches runs on the flight controller (esp), what pi
// reaches on the Pi. One both reach is compiled into each (a copy on each, its own memory); neither: in no program.
// jobs: the panel's; a function one of them starts, or calls, is that job's (job: its name), wherever the job runs.
// { name: { esp, pi, job } }
function rtRunsOn(files, jobs = []) {
  const names = Object.keys(files).filter(k => k !== 'tick' && k !== 'pi');
  const on = Object.fromEntries(names.map(n => [n, { esp: false, pi: false, job: '' }]));
  const walk = (src, side, v = true) => { for (const n of rtCallsIn(src, names)) if (!on[n][side]) { on[n][side] = v; walk(files[n], side, v); } };
  if (files.tick != null) walk(files.tick, 'esp');
  if (files.pi != null) walk(files.pi, 'pi');
  for (const j of jobs) if (j.fn && on[j.fn]) { on[j.fn].job = j.name; walk(files[j.fn], 'job', j.name); }
  return on;
}
const RT_S_DOC = {
  t: 's since the runtime started', gyro: 'rad/s, in the IMU chip\'s axes', acc: 'm/s², specific force in the chip\'s axes (+1 g up when still)',
  imuOk: '1: this IMU sample is new', mag: 'µT, or null without a compass', baro: 'm, pressure altitude, or null', baroNew: '1 on the step a new reading came',
  range: 'm, the rangefinder, or null (−1 out of reach)', vbatt: 'V, the motors\' pack, or 0', panic: '1: the outputs are held safe (what it returns isn\'t sent)',
  linkAge: 's since the last knob frame', outputs: 'the output channels wired',
  dev: 'the design\'s own devices, by name: each null until it has a reading (on the drone: until a driver reads it)',
  flow: 'the camera\'s flow from the Pi, or null', 'flow.stamp': 's, the camera interval on the program\'s clock', 'flow.rate': 'rad/s, forward and left',
  'flow.gyro': 'rad/s, the chip\'s gyro over the same interval', 'flow.offset': 'm, the camera from the IMU', 'flow.range': 'm, the height it measured with',
  'flow.quality': '0–1', 'flow.age': 's since this reading', 'flow.fresh': '1: a new reading',
  zoom: '1/s, how fast the camera\'s picture grows (nearer by that part of its distance a second), or null', fix: 'how far off its place is, from a base on the ground: on one step, else null', 'fix.x': 'm', 'fix.y': 'm', 'fix.z': 'm', 'fix.sure': 'm, one sigma',
  tile: 'a piece of floor a base knows: on one step, else null', 'tile.x': 'm', 'tile.y': 'm', 'tile.z': 'm, its height', spare: 'nothing (room for more show values)',
  near: 'what is around it, by the base\'s live map (Navigation), or null without one', 'near.age': 's since the map last came', 'near.free': 'm it can go in 16 directions before something solid or unseen is too near: the first ahead, on to the left',
  'near.solid': 'm, the same for solid things only', 'near.nearest': 'm to the nearest solid thing at its height (4: none)', 'near.nearF': 'that way: forward part', 'near.nearL': 'and left part', 'near.body': 'm, how near to its middle nothing may be',
  'near.way': '0 no goal, 1 on its way, 2 there, 3 as near as it gets', 'near.goF': 'the way to go now: forward part', 'near.goL': 'and left part', 'near.left': 'm still to go', 'near.look': '1: its camera looks ahead, it sees where its nose points',
  fc: 'the flight controller, from its telemetry', 'fc.age': 's since its telemetry', 'fc.panic': '1: its outputs held safe', 'fc.running': '1: its program runs',
  'fc.gyro': 'rad/s', 'fc.acc': 'm/s²', 'fc.show': 'the values tick shows, by name',
};
const RT_BUILTINS = [
  ['add(a, b)', '3-vectors: a + b'], ['sub(a, b)', '3-vectors: a − b'], ['scl(v, k)', 'a 3-vector times a number'], ['dot(a, b)', 'dot product'], ['crs(a, b)', 'cross product'],
  ['nrm(v)', 'a 3-vector\'s length'], ['unit(v)', 'the same direction at length 1'], ['m3v(M, v)', '3×3 matrix (9 numbers, row by row) times a vector'], ['m3T(M)', 'Mᵀ'], ['m3m(A, B)', 'A·B'],
  ['qmul(a, b)', 'quaternions [w, x, y, z]: a·b'], ['qnorm(q)', 'q at length 1'], ['qmat(q)', 'the rotation matrix of q'], ['matToQuat(M)', 'the quaternion of a rotation matrix'],
  ['clamp(x, lo, hi)', 'x held between lo and hi'], ['log(\'label\', x, …)', 'a line in the console: labels and values. On the drone each log line sends at most 20 a second'],
  ['motorAngle(s, i)', 'how far the motor on output i (0: the first) has turned [rad]; null: no encoder, or no answer'], ['motorSpeed(s, i)', 'how fast it turns [rad/s], or null'],
  ['trace()', 'this loop\'s calls are kept (Trace tab; the bench pauses there)'],
  ['G', '9.81 m/s²'], ['D2R', 'degrees to radians'], ['R2D', 'radians to degrees'],
  ...['sin', 'cos', 'tan', 'asin', 'acos', 'atan', 'atan2', 'sqrt', 'abs', 'exp', 'log', 'pow', 'min', 'max', 'floor', 'ceil', 'round', 'sign', 'PI'].map(f => [`Math.${f}${f === 'PI' ? '' : '()'}`, 'as in JavaScript']),
  ['new Array(n).fill(0)', 'a list (up to 48); .map, .reduce, .push, for … of'],
];
// The fields of a signature's type, flattened: [path, type string]
function rtCtxFields(prefix, t, out, depth = 0) {
  const tt = t.k === 'opt' ? t.t : t;
  out.push([prefix, tstr(t)]);
  if (tt.k === 'rec' && (depth < 2 || depth < 3 && prefix.startsWith('s.dev.'))) for (const [k, f] of Object.entries(tt.f)) rtCtxFields(prefix + '.' + k, f, out, depth + 1);
  return out;
}
// What `file` (a function of the project, or of the library when opts.library) can use, in groups: [[title, [[code,
// about, what to insert]…]]…]. The entry functions get their inputs and what they return from the signature the
// compiler checks; every function gets the constants, the project's other functions and the built-ins.
function rtContext(project, file, opts = {}) {
  let panel = null; try { panel = typeof project.panel === 'object' && project.panel && project.panel.knobs && project.panel.show ? project.panel : rtPanel(project.panel); } catch (e) {}
  let consts = {}; try { consts = typeof project.constants === 'string' ? JSON.parse(project.constants || '{}') : project.constants || {}; } catch (e) {}
  const files = project.files || {}, groups = [], grp = (name, rows) => { if (rows.length) groups.push([name, rows]); };
  if ((file === 'tick' || file === 'pi') && panel) {
    const devs = file === 'pi' ? [] : rtDevicesNow(), sig = file === 'pi' ? rtPiSig(panel, true) : rtSig(panel, true, devs.length ? devs : null), rows = [['st', 'memory between loops: if (st.x == null) st.x = 0', 'st.']];
    for (const [path, ts] of rtCtxFields('s', sig.args[1], [])) if (path !== 's') rows.push([path, (RT_S_DOC[path.slice(2)] ? RT_S_DOC[path.slice(2)] + ' · ' : '') + ts]);
    for (const k of panel.knobs) rows.push(['knobs.' + k.name, `${k.label !== k.name ? k.label + ' · ' : ''}${k.kind === 'slider' || k.kind === 'pi' ? `${rtFmt(k.min)} to ${rtFmt(k.max)}` : k.kind === 'switch' ? '0 or 1' : '1 while pressed'}${k.from === 'pi' ? ', the Pi sets it' : ''}`]);
    rows.push(['dt', 's since the last call']);
    grp('Its inputs', rows);
    const show = file === 'pi' ? panel.pi.show : panel.show, outs = file === 'pi' ? [] : rtOutputsNow();
    grp('It returns', [['out: [ … ]', file === 'pi' ? 'the "from": "pi" knobs\' values, in the panel\'s order' : `what each output gets, in this order (up to ${RT_OUT_MAX}); OFF lets its motor go`],
      ...outs.map((o, i) => [`out[${i}]`, `${o.name} · ${o.unit}, ${rtFmt(o.lo)} to ${rtFmt(o.hi)}${o.zero === o.lo && !o.zero ? '' : `, ${rtFmt(o.zero)}: ${o.rest}`}`]),
      ...show.map(n => ['show.' + n, 'listed in the panel\'s show']), ['panic', '1 stops the motors (it latches)']]);
  } else if (panel?.jobs?.some(j => j.fn === file) && !opts.library) {   // (a job's function: what it takes, by group; its parameters; what it gives)
    const j = panel.jobs.find(j => j.fn === file), all = jobValues(panel, j.name), rows = [['st', 'memory between calls: if (st.x == null) st.x = 0', 'st.'], ['s.t', 's since it started']];
    for (const g of jobInputs(j, panel).groups) {
      rows.push([`s.${g.name}`, jobGroupLabel(g.name, panel) + ', or null while nothing of it is heard'], [`s.${g.name}.age`, 's since it was measured']);
      for (const f of g.fields) { const v = all.find(v => v.id === `${g.name}.${f.field}`); rows.push([`s.${g.name}.${f.field}`, [v.about, v.unit, f.n > 1 ? `${f.n} numbers` : ''].filter(Boolean).join(' · ')]); }
    }
    for (const p of j.params) rows.push(['knobs.' + p.name, `${p.label !== p.name ? p.label + ' · ' : ''}${p.kind === 'switch' ? '0 or 1' : `${rtFmt(p.min)} to ${rtFmt(p.max)}`}${p.unit ? ' ' + p.unit : ''}`]);
    rows.push(['dt', 's since the last call']); grp('Its inputs', rows);
    grp('It returns', j.gives.map(g => [g.name + ': …', (g.label !== g.name ? g.label : 'a number') + (g.unit ? ' · ' + g.unit : '') + (g.to ? ` · sets ${panel.knobs.find(k => k.name === g.to)?.label || g.to}` : '')]));
  } else {
    const args = rtFnSig(file, files[file]) || [];
    const users = Object.keys(files).filter(k => k !== file && rtCallsIn(files[k], [file]).length);
    grp('Its inputs', args.map(a => [a, 'a parameter' + (a === 'st' ? ': memory, as its caller gives it' : '')]).concat(opts.library ? [] : [['', users.length ? 'called by ' + users.join(', ') : 'nothing calls it yet']]).filter(r => r[0] || r[1]));
  }
  const said = Object.assign({}, ...(panel?.tags || []).map(t => t.constants));   // (what the panel's tags say each is)
  grp('Constants', Object.entries(consts).map(([k, v]) => ['C.' + k, (said[k] ? said[k] + ' · ' : '') + (Array.isArray(v) ? `[${v.length}] ${v.slice(0, 4).map(rtFmt).join(', ')}${v.length > 4 ? ', …' : ''}` : typeof v === 'number' ? rtFmt(v) : typeof v === 'object' ? 'a record' : String(v))]));
  grp('Project functions', Object.keys(files).filter(k => k !== 'tick' && k !== 'pi' && k !== file).sort().map(k => [`${k}(${(rtFnSig(k, files[k]) || ['…']).join(', ')})`, rtFnAbout(files[k])]));
  grp('Built in', RT_BUILTINS);
  return groups;
}

// The values of one debug record (LOGV, TRACE) as the IDE shows them: [{ label } | { name, value }].
// at(k) → the floats of pair k (a Float32Array or array).
function rtDecode(site, floatsOf) {
  const out = []; let k = 0;
  for (const p of site.parts) {
    if (p.label !== undefined) { out.push({ label: p.label }); continue; }
    if (p.none) { out.push({ name: p.name, value: undefined }); continue; }
    const f = floatsOf(k++);
    out.push({ name: p.name, value: f ? rtValue(p.t, f, 0) : undefined, t: p.t });
  }
  return out;
}
// A value of type t from floats (the arena layout, rn-compile.js).
function rtValue(t, f, at) {
  switch (t.k) {
    case 'num': return f[at];
    case 'enum': return t.vals[f[at]] ?? f[at];
    case 'arr': { const n = tsize(t.el), o = []; for (let i = 0; i < t.n; i++) o.push(rtValue(t.el, f, at + i * n)); return o; }
    case 'list': { const n = t.el ? tsize(t.el) : 1, len = Math.max(0, Math.min(t.cap, f[at] | 0)), o = []; for (let i = 0; i < len; i++) o.push(t.el ? rtValue(t.el, f, at + 1 + i * n) : f[at + 1 + i]); return o; }
    case 'ring': { const n = tsize(t.el), len = f[at] | 0, head = f[at + 1] | 0, o = []; for (let i = 0; i < len; i++) o.push(rtValue(t.el, f, at + 2 + ((head + i) % t.cap) * n)); return o; }
    case 'opt': return f[at] ? rtValue(t.t, f, at + 1) : null;
    case 'rec': { const o = {}; let a = at; for (const [k, ft] of Object.entries(t.f)) { o[k] = rtValue(ft, f, a); a += tsize(ft); } return o; }
  }
  return undefined;
}
// A short text of a value: 0.123, [0.1, 0.2, 9.8], { out: [...], panic: 0 }.
function rtFmt(v, depth = 0) {
  if (v === undefined) return '–';
  if (v === null) return 'null';
  if (typeof v === 'number') return !Number.isFinite(v) ? String(v) : Number.isInteger(v) && Math.abs(v) < 1e6 ? String(v) : Math.abs(v) >= 1000 || Math.abs(v) < 1e-3 && v !== 0 ? v.toExponential(2) : (+v.toPrecision(4)).toString();
  if (typeof v === 'string') return `'${v}'`;
  if (Array.isArray(v)) return depth > 2 ? '[…]' : `[${v.map(x => rtFmt(x, depth + 1)).join(', ')}]`;
  if (typeof v === 'object') return depth > 2 ? '{…}' : `{ ${Object.entries(v).map(([k, x]) => `${k}: ${rtFmt(x, depth + 1)}`).join(', ')} }`;
  return String(v);
}

if (typeof module !== 'undefined') module.exports = { rtStarterMoves, rtStarterUntouched, rtPanelJobs, rtLabel, rtKnobKeepable, rtKnobDiffers, rtKnobDigits, rtKnobRound, rtSleepFrom, rtSleepMsg, rtTagged, rtDesignLinks, rtFromDesign, rtToDesign, rtTagsKnow, rtTagsFor, rtEditValues, rtSamples, rtKnobCapWhy, rtAdoptKnobs, rtDefaults, RT_BLANK, rtLikeness, rtMadeFrom, rtReached, rtDeadWhy, rtGoals, rtHoldsPlace, RT_GOALS, RT_HOLD, rtResetProject, rtPiCapWhy, rtPiLayoutBytes, RT_PI_OUT_MAX, rtPiOutList, rtStarterFor, RT_STICKS, RT_PILOT, rtPiRunner, RT_PI_S_BASE, RT_PI_S_MORE, RT_PI_S_NEAR, RT_PI_ARENA_MAX, RT_PI_CODE_MAX, RT_PI_IMG_MAX, rtPiSig, rtPiSampleS, rtPiLayout, rtPiImage, RT_STATE_MAX, RT_ARENA_MAX, RT_CODE_MAX, RT_SIZES, RT_SIZE_OLD, rtSizeFrom, rtTooBig, RT_OUT_MAX, RT_KNOB_MAX, RT_SHOW_MAX, RT_IMG_MAX, RT_S_FIELDS, rtPanel, rtSig, rtLayout, rtSampleS, rtCompile, rtImage, rtDecode, rtValue, rtFmt };
