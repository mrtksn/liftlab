#!/usr/bin/env node
'use strict';
// Daylight's arithmetic: the sun, its marks, the sky's colours, the weather and what the map's environment does to them.
const assert = require('assert'), M = require('../js/daylight-model.js'), D = M.DAY_DEF;
const env = { wind: 0, light: 1, texture: 0.8, ambient: 25, pressure: 101325, humidity: 50 }, look = (o = {}, e = {}) => M.dayLook({ hour: 12, weather: 'clear', scale: 1, theme: 'light', ...o, env: { ...env, ...e } });
const near = (a, b, d, what) => assert(Math.abs(a - b) <= d, `${what}: ${a}, not ${b}`), level = L => M.dayLum(M.dayLevel(L));

// The sun: highest at noon, the same before and after it, a unit vector; it rises in the east and sets in the west
near(M.daySun(12).el, 90 - D.sun.latitude + D.sun.declination, 1e-6, 'noon'); near(M.daySun(9).el, M.daySun(15).el, 1e-9, '9 and 15 h');
for (let h = 0; h < 24; h += 0.5) near(Math.hypot(...M.daySun(h).dir), 1, 1e-9, 'a direction');
{ const a = (D.sun.north + 90) * Math.PI / 180, west = [Math.cos(a), Math.sin(a)], w = h => { const d = M.daySun(h).dir; return d[0] * west[0] + d[1] * west[1]; }; assert(w(18) > 0.8 && w(6) < -0.8, 'it sets in the west'); }
for (const el of [-6, 0, 6, 30]) for (const half of ['am', 'pm']) near(M.daySun(M.dayHourAt(el, half)).el, el, 1e-6, `${el}° ${half}`);
assert(Number.isFinite(M.dayHourAt(89, 'am')), 'a height it never has');

// The marks: in the day's order, on the slider's steps, and called by their own names
const marks = M.dayMarks(); assert.deepStrictEqual(marks.map(m => m.hour), marks.map(m => m.hour).sort((a, b) => a - b), 'the marks are in order');
for (const m of marks) { near(m.hour * 60 / M.DAY_STEP, Math.round(m.hour * 60 / M.DAY_STEP), 1e-6, m.label + ' on a step'); assert(m.hour >= 0 && m.hour < 24); assert.strictEqual(M.dayName(m.hour), m.label, 'the mark\'s name'); }
assert(marks.some(m => m.label === 'Golden hour')); assert.strictEqual(M.dayClock(18 + 1 / 6), '18:10'); assert.strictEqual(M.dayName(10), 'Morning'); assert.strictEqual(M.dayName(3), 'Night');

// The sky: the file's heights in order, no jump between them, all of it colours
assert(D.sky.every((k, i) => !i || k.el > D.sky[i - 1].el), 'heights in order');
for (const w of ['auto', ...Object.keys(D.weathers)]) for (const theme of ['light', 'dark']) for (let h = 0; h < 24; h += 0.25) {
  const L = look({ hour: h, weather: w, theme }), N = look({ hour: h + 0.02, weather: w, theme });
  for (const k in L) for (const [i, v] of [].concat(L[k]).entries()) { if (typeof v === 'string') continue; assert(Number.isFinite(v), `${w} ${h} ${k}`); if (!/^(view|el|moonDir)$/.test(k)) assert(Math.abs([].concat(N[k])[i] - v) < 0.12, `${w} at ${h}: ${k} jumps`); }
  for (const k of ['zenith', 'horizon', 'glow', 'cloud', 'shade']) assert(L[k].every(v => v >= 0 && v <= 1), k);
}
assert(level(look()) > 2.2 * level(look({ hour: 0 })), 'noon is lighter than midnight'); assert(level(look({ hour: 0 })) > 0.15, 'a night you can fly in');
{ const g = look({ hour: 18.1 }), n = look(); assert(g.sunC[0] / g.sunC[2] > 1.8 * n.sunC[0] / n.sunC[2], 'the golden hour is golden'); }
assert(look({ hour: 0 }).stars > 0.5 && !look().stars && look({ hour: 0 }).windows > 0.2 && !look().windows, 'stars and windows at night'); assert(look({ theme: 'dark' }).sunI < look().sunI, 'the dark theme\'s light');

// The weather, from the map and picked
const auto = e => M.dayWeather('auto', { ...env, ...e });
assert.strictEqual(auto({}), 'cloudy'); assert.strictEqual(auto({ humidity: 20 }), 'clear'); assert.strictEqual(auto({ humidity: 70 }), 'overcast'); assert.strictEqual(auto({ humidity: 88 }), 'rain');
assert.strictEqual(auto({ humidity: 88, wind: 12 }), 'storm'); assert.strictEqual(auto({ humidity: 97 }), 'fog'); assert.strictEqual(auto({ humidity: 97, wind: 5 }), 'rain'); assert.strictEqual(auto({ humidity: NaN }), 'cloudy');
assert.strictEqual(M.dayWeather('fog', env), 'fog'); assert.strictEqual(M.dayWeather('nonsense', env), 'cloudy'); assert(D.auto.every(r => D.weathers[r.weather]));
{ const warm = look({ weather: 'rain' }), cold = look({ weather: 'rain' }, { ambient: -3 }), mild = look({ weather: 'snow' });
  assert(warm.rain && !warm.snow && warm.wet && !warm.settled, 'rain'); assert(!cold.rain && cold.snow && cold.settled && !cold.wet, 'rain in the cold is snow'); assert(mild.snow && !mild.settled && mild.wet, 'snow in the warm doesn\'t settle'); }

// The environment: each setting does something, and strange values nothing bad
assert(level(look({}, { light: 0 })) < 0.35 * level(look()), 'Light'); assert(M.dayLum(look({}, { pressure: 60000 }).zenith) < 0.8 * M.dayLum(look().zenith), 'thin air'); assert(look({}, { humidity: 90 }).view < look({}, { humidity: 10 }).view, 'humidity');
assert(look({}, { texture: 0 }).water === 1 && look().water === 0, 'water'); { const r = L => L.horizon[0] / L.horizon[2]; assert(r(look({}, { ambient: 43 })) > r(look()) && r(look({}, { ambient: -10 })) < r(look()), 'hot and cold'); }
assert(look({ scale: 8, weather: 'fog' }).view > look({ weather: 'fog' }).view, 'the full-scale city');
for (const v of [undefined, NaN, Infinity, -1e9, 1e9]) for (const k of Object.keys(env)) for (const x of Object.values(look({ weather: 'auto' }, { [k]: v }))) for (const y of [].concat(x)) assert(typeof y === 'string' || Number.isFinite(y), `${k} = ${v}`);
console.log(`daylight: ${marks.map(m => `${m.label} ${M.dayClock(m.hour)}`).join(', ')}; ${Object.keys(D.weathers).length} weathers`);
