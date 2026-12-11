// Loads the simulator's maths (js/math.js) and the step compiler and runner (js/rn-*.js) into
// node, as globals, for the tools in this folder.
'use strict';
const vm = require('vm'), fs = require('fs'), path = require('path');
const JS = path.join(__dirname, '..', 'js');
const ctx = vm.createContext({ console, Math, Float32Array, Float64Array, Int32Array, Uint8Array, Array, Object, Number, JSON, Map, Set, Error, structuredClone, performance: { now: () => 0 } });
vm.runInContext(fs.readFileSync(path.join(JS, 'math.js'), 'utf8'), ctx, { filename: 'math.js' });
for (const k of ['bls', 'qmat', 'matToQuat']) global[k] = vm.runInContext(k, ctx);
for (const f of ['rn-parse.js', 'rn-ops.js', 'rn-compile.js', 'rn-vm.js']) Object.assign(global, require(path.join(JS, f)));
