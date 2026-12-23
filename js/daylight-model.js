'use strict';
// Daylight, the arithmetic: where the sun stands at an hour, the colours of the sky there, the weather, and what the
// map's environment does to them. All its numbers are in defaults/daylight.json. js/daylight.js draws it.
// It only reads the environment: nothing here is ever read by the physics or by a sensor.   docs/daylight.md

const DAY_DEF = (typeof LL_DEFAULTS !== 'undefined' ? LL_DEFAULTS : require('./defaults-data.js')).daylight;
const DAY_D2R = Math.PI / 180;
const dayClamp = (v, lo = 0, hi = 1) => Math.min(hi, Math.max(lo, v));
const dayMix = (a, b, k) => Array.isArray(a) ? a.map((v, i) => v + (b[i] - v) * k) : a + (b - a) * k;
const dayHex = h => [1, 3, 5].map(i => parseInt(h.slice(i, i + 2), 16) / 255);
const dayLum = c => 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
const dayNum = (v, or) => Number.isFinite(v) ? v : or;

/* ── the sun ── */
// Its height [deg] and direction (a unit vector on the map's axes) at an hour, 0 to 24. Noon is at 12.
function daySun(hour, P = DAY_DEF.sun) {
  const la = P.latitude * DAY_D2R, de = P.declination * DAY_D2R, H = (hour - 12) * 15 * DAY_D2R, a = P.north * DAY_D2R;
  const up = Math.sin(la) * Math.sin(de) + Math.cos(la) * Math.cos(de) * Math.cos(H);
  const east = -Math.cos(de) * Math.sin(H), north = Math.cos(la) * Math.sin(de) - Math.sin(la) * Math.cos(de) * Math.cos(H);
  return { el: Math.asin(dayClamp(up, -1, 1)) / DAY_D2R, dir: [north * Math.cos(a) + east * Math.sin(a), north * Math.sin(a) - east * Math.cos(a), up] };
}
// The hour it stands that high, before or after noon (it never does: the nearest it comes)
function dayHourAt(el, half, P = DAY_DEF.sun) {
  const la = P.latitude * DAY_D2R, de = P.declination * DAY_D2R;
  const H = Math.acos(dayClamp((Math.sin(el * DAY_D2R) - Math.sin(la) * Math.sin(de)) / (Math.cos(la) * Math.cos(de)), -1, 1)) / DAY_D2R / 15;
  return half === 'am' ? 12 - H : 12 + H;
}
const DAY_STEP = 5;   // minutes: what the slider moves by, and where the marks sit
const dayRound = h => Math.round(h * 60 / DAY_STEP) * DAY_STEP / 60;
const dayMarks = () => DAY_DEF.marks.map(m => ({ key: m.key, label: m.label, hour: dayRound(m.hour ?? dayHourAt(m.el, m.half)) }));
function dayName(hour) { const el = daySun(hour).el, n = DAY_DEF.names.find(x => el < x.below) || DAY_DEF.names[DAY_DEF.names.length - 1]; return hour < 12 ? n.am : n.pm; }
function dayClock(hour) { const m = Math.round(hour * 60) % 1440; return `${String(Math.floor(m / 60)).padStart(2, '0')}:${String(m % 60).padStart(2, '0')}`; }

/* ── the sky at a height of the sun, between the two nearest of the file's ── */
const DAY_KEYS = DAY_DEF.sky.map(k => Object.fromEntries(Object.entries(k).map(([n, v]) => [n, typeof v === 'string' ? dayHex(v) : v])));
function daySky(el) {
  const K = DAY_KEYS, i = K.findIndex(k => k.el >= el); if (i < 0) return { ...K[K.length - 1] }; if (i === 0) return { ...K[0] };
  const a = K[i - 1], b = K[i], k = (el - a.el) / (b.el - a.el), out = {}; for (const n in a) out[n] = dayMix(a[n], b[n], k); return out;
}

/* ── the weather ── */
// "auto": what the map's environment makes of it: the first line of the file's "auto" that holds
function dayWeather(pick, env) {
  if (pick !== 'auto' && DAY_DEF.weathers[pick]) return pick;
  const has = { humidity: dayNum(env.humidity, 50), wind: dayNum(env.wind, 0), ambient: dayNum(env.ambient, 25) };
  return (DAY_DEF.auto.find(r => Object.entries(r).every(([k, v]) => k === 'weather' || (has[k] >= v[0] && has[k] < v[1]))) || { weather: 'clear' }).weather;
}

// All the view draws, as numbers and colours [r, g, b] (0 to 1).
//   o   { hour, weather, env: { wind, light, texture, ambient, pressure, humidity }, scale (the map's), theme }
function dayLook(o) {
  const e = o.env, M = DAY_DEF.map, key = dayWeather(o.weather, e), W = DAY_DEF.weathers[key], S = daySun(o.hour), K = daySky(S.el);
  const T = dayNum(e.ambient, 25), hum = dayClamp(dayNum(e.humidity, 50) / 100), air = dayClamp(dayNum(e.pressure, 101325) / 101325, 0.3, 1.1);
  const bright = dayMix(M.darkest, 1, dayClamp(dayNum(e.light, 1))) * (DAY_DEF.themes[o.theme] || DAY_DEF.themes.light).exposure;
  let rain = W.rain || 0, snow = W.snow || 0; if (rain && T <= M.freeze) { snow = Math.max(snow, rain); rain = 0; }   // (cold enough: it comes down as snow)
  // Thin air: a deeper blue. Hot: a warm haze low down, cold: a blue one. Cloud: grey, and darker under a thick one.
  let zenith = dayMix(K.zenith, K.zenith.map(v => v * 0.35), dayClamp((1 - air) * 1.4)), horizon = K.horizon;
  const low = dayLum(horizon), hot = dayClamp((T - M.hot) / 15), cold = dayClamp((M.cold - T) / 15);
  horizon = dayMix(horizon, [low * 1.1, low, low * 0.84], hot * 0.45); horizon = dayMix(horizon, [horizon[0] * 0.88, horizon[1] * 0.96, Math.min(1, horizon[2] * 1.05)], cold);
  const grey = W.grey || 0, dim = (1 - (W.dark || 0)) * bright, g = dayLum(horizon) * 0.92, cloudy = [g * 0.95, g, g * 1.06];
  zenith = dayMix(zenith, cloudy.map(v => v * 0.9), grey); horizon = dayMix(horizon, cloudy, grey);
  const lit = v => v.map(c => dayClamp(c * dim)), sun = W.sun ?? 1, view = Math.min(W.view || Infinity, M.view * (1.5 - hum) / air * (1 - 0.35 * hot)) * Math.max(1, o.scale > 2 ? 4 : 1);
  const up = -S.dir[2], hyp = Math.hypot(S.dir[0], S.dir[1]) || 1, moonEl = dayClamp(Math.asin(dayClamp(up, -1, 1)) / DAY_D2R * 0.8 + 12, 18, 55) * DAY_D2R;
  return {
    weather: key, el: S.el, sunDir: S.dir, moonDir: [-S.dir[0] / hyp * Math.cos(moonEl), -S.dir[1] / hyp * Math.cos(moonEl), Math.sin(moonEl)],
    zenith: lit(zenith), horizon: lit(horizon), glow: lit(dayMix(K.glow, cloudy, grey * 0.85)), glowK: K.glowK * (1 - 0.75 * grey),
    sunC: K.sun, sunI: K.sunI * sun * bright, disc: dayClamp(sun * 1.1 - 0.1) * dayClamp((S.el + 2) / 2), moonC: dayHex(DAY_DEF.moon), moonI: K.moonI * dayMix(0.35, 1, sun) * bright,
    amb: dayMix(K.amb, [1, 1, 1].map(() => dayLum(K.amb)), grey * 0.8), gnd: K.gnd, ambI: K.ambI * (1 + 0.95 * (1 - sun) * dayClamp((S.el + 4) / 10)) * dim,
    cloud: lit(dayMix(K.cloud, cloudy.map(v => v * 1.08), grey * 0.8)), shade: lit(dayMix(K.shade, cloudy.map(v => v * 0.78), grey * 0.8)), cover: W.cover, stars: K.stars * dayClamp(1 - W.cover * 0.95) * dayClamp(1.2 - hum * 0.4),
    windows: dayClamp(Math.max(K.windows, (1 - dim) * 0.45 - 0.05)), view, rain, snow, storm: W.lightning || 0, wet: rain > 0 || (snow > 0 && T > M.freeze) ? 1 : 0, settled: snow > 0 && T <= M.freeze ? 1 : 0,
    grain: dayClamp(dayNum(e.texture, 0.8)), water: dayClamp(1 - dayNum(e.texture, 0.8) / 0.18),
  };
}
// How light the ground is there, against its own colour: for what is drawn on it unlit
const dayLevel = L => dayMix(L.amb, L.gnd, 0).map((v, i) => v * L.ambI + L.sunC[i] * L.sunI * Math.max(0, L.sunDir[2]) + L.moonC[i] * L.moonI * Math.max(0, L.moonDir[2]));

if (typeof module !== 'undefined') module.exports = { DAY_DEF, DAY_KEYS, DAY_STEP, daySun, dayHourAt, dayMarks, dayName, dayClock, daySky, dayWeather, dayLook, dayLevel, dayLum, dayMix, dayHex };
