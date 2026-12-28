'use strict';
// What every browser test needs: LiftLab served from this folder, and Chrome. They need Playwright (PLAYWRIGHT_PATH,
// or where `require('playwright')` finds it) and Chrome (CHROME_PATH).
const fs = require('fs'), http = require('http'), path = require('path');
const root = path.resolve(__dirname, '..');
const firstOf = list => list.find(p => p && fs.existsSync(p));
const PLAYWRIGHT = firstOf([process.env.PLAYWRIGHT_PATH, path.join(process.env.HOME || '', '.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright')]) || 'playwright';
const CHROME = firstOf([process.env.CHROME_PATH, '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', '/usr/bin/google-chrome', '/usr/bin/chromium']);
const TYPES = { '.js': 'application/javascript', '.cjs': 'application/javascript', '.css': 'text/css', '.html': 'text/html', '.json': 'application/json', '.wasm': 'application/wasm', '.png': 'image/png', '.svg': 'image/svg+xml' };
// read(at, file): another file's bytes for that address, or nothing: the one in the folder.
function serve(read) {
  return http.createServer((req, res) => {
    const at = decodeURIComponent(new URL(req.url, 'http://localhost').pathname).replace(/^\/$/, '/index.html'), file = path.resolve(root, '.' + at);
    if (!file.startsWith(root + path.sep)) { res.writeHead(403).end(); return; }
    const send = data => { res.setHeader('Cache-Control', 'no-store'); res.setHeader('Content-Type', TYPES[path.extname(file)] || 'application/octet-stream'); res.end(data); };
    const own = read?.(at, file); if (own) { send(own); return; }
    fs.readFile(file, (err, data) => err ? res.writeHead(404).end() : send(data));
  });
}
// On a Mac the 3D view is drawn by the graphics chip, whatever a test asks for: many times faster than in software.
const GPU = process.platform === 'darwin' ? ['--use-angle=metal', '--enable-gpu', '--ignore-gpu-blocklist'] : null;
const launch = ({ args = [], ...o } = {}) => require(PLAYWRIGHT).chromium.launch({ executablePath: CHROME, headless: true, args: GPU ? [...args.filter(a => !/swiftshader|angle|gpu/.test(a)), ...GPU] : args, ...o });
// In the page (page.addInitScript(flying)): the simulated drones flown as fast as this computer goes.
function flying() {
  window.testFly = async (seconds, until = () => false) => {   // steps every drone; true when until() came true
    const end = fleet.time + seconds; running = false;
    while (fleet.time < end - 1e-9) { if (until()) return true; fleetStep(100); await new Promise(r => setTimeout(r, 0)); }
    return until();
  };
  window.testReady = async () => { while (!brt.ready) await new Promise(r => setTimeout(r, 20)); };
  window.testLift = async (key, height = 0.5) => {   // a layout's own program: Run, Arm, Take off, until it's up
    if (key) loadPreset(key); else doReset();
    running = false; await testReady(); if (!simLaunch()) throw Error('no program to take off with');
    if (!await testFly(20, () => S.p[2] > height || S.crashed) || S.crashed) throw Error(`${key || 'it'} did not take off: z ${S.p[2].toFixed(2)} ${S.crashed || ''} ${runtimeState()}`);
  };
}
module.exports = { root, serve, launch, flying };
