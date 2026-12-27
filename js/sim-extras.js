'use strict';
// Extra physics: what the simulator works out only when it is asked to, each switched by itself and with what it costs in time
// beside it (the Environment tab's Extra physics; docs/simulation-physics.md). Another kind is another entry here:
//   key, on, off   where its switch is in the environment (sim.js DEFAULT_ENVIRONMENT) and what it is on and off
//   label, note    what it is called, and what it does, in a line
//   share          how much longer a physics step takes with it: measured on the Quad X (tools/benchmark_extras.cjs)
//   flies          only for a robot with propellers; or ground: its label and note for one without
// Its code runs only where the environment says so, and tells extraTook how long it took, now and then.
const SIM_EXTRAS = [
  { id: 'structure', key: 'structure', on: true, off: false, label: 'Vibration through the structure', note: 'Arms, rods and soft mounts bend and ring as the motors shake them; what a sensor\'s chip filters and what it folds down', share: 0.18 },
  { id: 'wakes', key: 'rotorSamples', on: 5, off: 1, label: 'Overlapping wakes at five points', note: 'A rotor under another feels its wash across the whole disk, not only at its middle', share: 0.02, flies: true },
  { id: 'sensors', key: 'sensorEffects', on: true, off: false, label: 'GPS sky view, barometer downwash', note: 'Buildings hide satellites from a GPS; the props\' wash presses on a barometer', share: 0.005, ground: ['GPS sky view', 'Buildings hide satellites from a GPS'] },
];
const extraOn = id => { const x = SIM_EXTRAS.find(x => x.id === id); return !!x && envr[x.key] === x.on; };
const extraSpent = Object.fromEntries(SIM_EXTRAS.map(x => [x.id, 0]));   // [ms] since the last picture (flight-model.js flightPerf)
// It took this long since t0, which stands for `times` such runs
const extraTook = (id, t0, times = 1) => { extraSpent[id] += (performance.now() - t0) * times; };
const extraTimed = (id, fn) => { const t = performance.now(), v = fn(); extraTook(id, t); return v; };
if (typeof module !== 'undefined') module.exports = { SIM_EXTRAS, extraOn, extraSpent, extraTook, extraTimed };
