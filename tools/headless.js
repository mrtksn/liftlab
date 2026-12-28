'use strict';
// The page's own scripts in Node, without a browser or a picture: the whole simulator, and each robot's program in the C runtime (as
// WASM), as the page has them.
//
//   const run = await require('./headless')({ layout: 'quadx' });
//   run((s) => { fleetStep(s * 2000); return S.p; }, 1.5)
//
// run(fn, …args) runs fn in the page's scope: it sees the page's names, and nothing of the test's but what it is given.
// layout: a shipped one ('' leaves the first). root: another copy of LiftLab. One page to a process.
// whole: every script counts as one the test depends on (tools/test.py), the page's own (PAGE) too.
const fs = require('fs'), path = require('path'), vm = require('vm');

// What only draws, lays out or edits: no flight comes out differently for it. tools/test.py doesn't fly the robots again when only
// these change (or index.html, but for its list of scripts): page_loads and browser_look are for them, and CI flies them all anyway.
const PAGE = /-ui\.js$|^(agent|agent-program|agent-tools(-more)?|app-console|audio|bench3d|bg-timer|card-over|card-pins|chat-markdown|daylight(-model)?|dock|drone-card|drone-compare|drone-gallery|fc-ide(-form)?|fc-lab-host|flight-views|freeze-log|go-spot|ground-map|gs-widgets|level-set|move-data|object-preview|object-settings|optics-preview|program-shelf|robot-words|room-survey|section-nav|share|sources|type-library-devices|ui|ui-components|ui-mode|ui-shell|view-buttons|view-settings|view3d|world-animation-audio|world-edit)\.js$/;

// A page that takes anything and says nothing
const quiet = (() => { const p = new Proxy(function () {}, { get: (t, k) => k === Symbol.toPrimitive ? () => 0 : k === Symbol.iterator ? function* () {} : k === 'length' ? 0 : k === 'then' ? undefined : k in t && k !== 'name' ? t[k] : p, set: () => true, apply: () => p, construct: () => p, has: () => true }); return p; })();
const Observer = class { observe() {} disconnect() {} takeRecords() { return []; } }, none = class {}, store = { getItem: () => null, setItem() {}, removeItem() {} };
function standIn() {
  Object.assign(global, { window: global, document: quiet, THREE: quiet, marked: quiet, DOMPurify: quiet, getComputedStyle: () => quiet, getSelection: () => null, matchMedia: () => ({ matches: false, addEventListener() {} }),
    innerWidth: 1200, innerHeight: 800, devicePixelRatio: 1, addEventListener() {}, removeEventListener() {}, dispatchEvent() {}, requestAnimationFrame() {}, cancelAnimationFrame() {}, localStorage: store, sessionStorage: store, indexedDB: undefined,
    location: { hash: '', search: '', href: 'http://localhost/', pathname: '/', host: 'localhost', hostname: 'localhost', protocol: 'http:', origin: 'http://localhost' }, fetch: () => Promise.reject(Error('offline')),
    ResizeObserver: Observer, IntersectionObserver: Observer, MutationObserver: Observer, HTMLElement: none, HTMLSelectElement: none, HTMLInputElement: none, Element: none, Node: none, Option: none, Audio: none, Image: none, Worker: class { postMessage() {} } });
  Object.defineProperty(global, 'navigator', { value: { userAgent: 'node', platform: 'node', clipboard: {} }, configurable: true });
}

module.exports = async function headless({ root = path.join(__dirname, '..'), layout = 'quadx', whole = false } = {}) {
  standIn();
  const timeout = global.setTimeout, interval = global.setInterval; global.setTimeout = global.setInterval = () => 0;   // (nothing starts by itself: the test's clock is the only one)
  const page = fs.readFileSync(path.join(root, 'index.html'), 'utf8'), failed = [];
  for (const [, f] of page.matchAll(/<script[^>]*src="js\/([^"?]*)/g)) if (!f.startsWith('vendor/')) try { vm.runInThisContext(fs.readFileSync(path.join(root, 'js', f), 'utf8'), { filename: f }); } catch (e) { failed.push(f + ': ' + e.message); }
  global.setTimeout = timeout; global.setInterval = interval;
  if (!whole) global.TEST_READS_LESS?.(f => path.dirname(f) === path.join(root, 'js') && PAGE.test(path.basename(f)) ? null : f === path.join(root, 'index.html') ? f + '#scripts' : f);
  const run = (fn, ...args) => typeof fn === 'string' ? vm.runInThisContext(fn) : vm.runInThisContext('(' + fn + ')')(...args);
  run.failed = failed;   // (a script that wants a real page as it loads: health-ui.js)
  run(() => { setTerrain('open', 1); const p = PRESETS.quadx.build(); cfg.frame.mass = p.frame; cfg.comps = p.comps; cfg.software = designProgram(); buildMaterials(); afterLoad(); fleetInit(); maps.ready = true; });
  await run('boardsLoad()');
  if (layout) run(l => { loadPreset(l); doReset(); }, layout);
  return run;
};
