// A flight log as the Pi writes it (runner/pi/flight_log.h), read in LiftLab (js/flight-log.js): the records, the tables,
// the zip and back; where it flew (js/log-replay.js logPath) and its inputs. With a folder made by tools/test_rt_program.js
// and runner/pi/test_rt_lab.c (flight_log.bin: a log a real dfb_pi kept), that one too.
//   node tools/test_flight_log.js [folder]
'use strict';
require('./lib.js');
const fs = require('fs'), path = require('path'), os = require('os'), { execFileSync } = require('child_process'), JS = f => path.join(__dirname, '..', 'js', f);
try { new CompressionStream('deflate-raw'); } catch (e) {   // (Node before 21.2: the browsers have it)
  const zlib = require('zlib'), { Duplex } = require('stream'), as = (C, raw) => function (how) { return how === 'deflate-raw' ? Duplex.toWeb(raw()) : new C(how); };
  globalThis.CompressionStream = as(CompressionStream, zlib.createDeflateRaw); globalThis.DecompressionStream = as(DecompressionStream, zlib.createInflateRaw);
}
const src = f => fs.readFileSync(JS(f), 'utf8');
for (const f of ['rt-program.js', 'mcap.js', 'flight-log.js']) Object.assign(globalThis, require(JS(f)));
globalThis.flSlicer = () => async () => {};
const link = src('drone-link.js'), replay = src('log-replay.js');
globalThis.eval(src('math.js').replace(/^'use strict';/, '').replace(/^const /gm, 'var ').replace(/^let /gm, 'var '));
globalThis.eval(`var DL_T = { STEP: 0, TIME: 1, FLAGS: 2 }, PDT = 0.0005; ${(link.slice(link.indexOf('const DL_STILL'), link.indexOf('function dlSample(f)'))).replace(/^const /gm, 'var ')}`);
globalThis.eval(`${replay.slice(replay.indexOf('const LOG_FLOW'), replay.indexOf('// Each motor')).replace(/^const /gm, 'var ')}\n${replay.slice(replay.indexOf('function logInputs'), replay.indexOf('function logFlyInputs'))}`);
let fails = 0; const CHECK = (ok, what) => { console.log(`${ok ? '  ok  ' : '  FAIL'} ${what}`); if (!ok) fails++; };

/* a log, written as the C does */
function writer() {
  const out = [], last = {};
  const put = (type, flags, t, d) => { const h = Buffer.alloc(8); h[0] = type; h[1] = flags; h.writeUInt16LE(d.length, 2); h.writeUInt32LE(Math.round(t * 1e4), 4); out.push(h, Buffer.from(d)); };
  return { put: (type, t, d) => put(type, 0, t, typeof d === 'string' ? Buffer.from(d) : d),
    floats(type, t, v) {
      const a = Float32Array.from(v), u = new Uint32Array(a.buffer), p = last[type]; last[type] = u;
      if (!p || p.length !== u.length) { put(type, 0, t, new Uint8Array(a.buffer)); return; }
      const codes = new Uint8Array((u.length + 3) >> 2), body = [];
      u.forEach((x, i) => { const d = (x ^ p[i]) >>> 0; if (!d) return; const c = d > 0xFFFF ? 3 : d > 0xFF ? 2 : 1; const n = c === 1 ? 2 : c + 1; codes[i >> 2] |= (n - 1) << (2 * (i & 3)); for (let j = 0; j < n; j++) body.push(d >>> (8 * j) & 255); });
      put(type, 1, t, Uint8Array.from([u.length, ...codes, ...body]));
    }, bytes: () => new Uint8Array(Buffer.concat(out)) };
}
(async () => {
  const snap = { files: { tick: 'function tick(st, s, k, dt) { log("speed", s.t, "gyro", s.gyro); return { out: [k.throttle, 0, 0, 0], panic: false, show: { a: s.t, b: s.baro } }; }' },
    panel: JSON.stringify({ knobs: [{ name: 'arm', kind: 'switch' }, { name: 'throttle', min: 0, max: 1, value: 0, stick: 'throttle' }, { name: 'go', kind: 'button' }], show: ['a', 'b'] }), constants: '{}' };
  const W = writer(), T0 = 5, rate = 100, secs = 12; let x = 0, v = 0;
  // Standing 2 s, then up to 1 m and forward at 0.5 m/s for 6 s, turning by nothing, nose down a little and pitching now and then
  const truth = t => { const up = Math.max(0, Math.min(1, (t - 2) / 1)); return { h: up, vx: t > 4 && t < 10 ? 0.5 : 0, pitch: t > 3 ? 0.1 * Math.sin(2 * (t - 3)) : 0, rate: t > 3 ? 0.2 * Math.cos(2 * (t - 3)) : 0 }; };
  W.put(FLR.MOUNT, T0, new Uint8Array(Float32Array.of(1, 0.03, 0, -0.02).buffer));
  W.put(FLR.CTL, T0, new Uint8Array(Uint32Array.of(2).buffer));
  for (let i = 0; i < secs * rate; i++) {
    const t = i / rate, q = truth(t), on = t >= 2, f = new Float32Array(11 + 21 + 4 + 2); v = q.vx; x += v / rate;
    f.set([i * 10, 100 + t, 4, 0, 300, 5, 0, i, 1234, 4, 2]);
    f.set([100 + t, 0, q.rate, 0, -9.81 * Math.sin(q.pitch), 0, 9.81 * Math.cos(q.pitch), 1, 0, 0, 0, 0, 1, 50 + q.h, 1, 0, 0, 7.4], 11);
    f.set([on ? 1500 : 1000, on ? 1500 : 1000, 1000, 1000], 32); f.set([t, 2 * t], 36);
    W.floats(FLR.TEL, T0 + t, f);
    if (i % 5 === 0) W.floats(FLR.KNOBS, T0 + t, [on ? 1 : 0, on ? 0.5 : 0, t > 6 && t < 6.15 ? 1 : 0]);
    if (i % 10 === 0) W.put(FLR.RANGE, T0 + t, new Uint8Array(Float32Array.of((q.h + 0.05) / Math.cos(q.pitch), 0.02).buffer));
    if (i % 3 === 0) { const r = (q.h + 0.05) / Math.cos(q.pitch), lever = [q.rate * -0.02, 0]; W.put(FLR.FLOW, T0 + t, new Uint8Array(Float32Array.of(0, 0.01, 0, 0, 0.8, q.rate - (v + lever[0]) / r, 0, 20, 0.1, 60, 5, 2, 3, 0.002).buffer)); }
    if (i % 50 === 0) { W.put(FLR.REPORT, T0 + t, 'power: channel 1 (motors\' pack) 7.41 V 3.20 A 12 mAh; channel 2 (second pack) 5.02 V 0.41 A 3 mAh'); const pic = Buffer.alloc(20 + 80 * 60, i & 255); pic.writeUInt16LE(80, 0); pic.writeUInt16LE(60, 2); pic.writeUInt32LE(i, 4); pic.writeFloatLE(8, 8); pic.writeFloatLE(2, 12); pic.writeFloatLE(1.5, 16); W.put(FLR.PIC, T0 + t, pic); if (i % 100 === 0) W.put(FLR.PIC_CAM, T0 + t, Buffer.concat([Buffer.from([2, 0, 0, 0]), pic])); }
  }
  W.put(FLR.CTL, T0 + secs, new Uint8Array(Uint32Array.of(1).buffer)); W.put(FLR.REPORT, T0 + secs, 'runtime: PANIC; a program runs; from the page; step 12000');
  const bytes = W.bytes(), L = await flParse(bytes);
  CHECK(L.odd === 0 && L.fc.v.length === 1200 && L.knobs.v.length === 240 && L.pics.length === 24 && L.more.length === 12 && L.more.every(p => p.cam === 2 && p.w === 80 && flPic(L, p)[0] === (p.frame & 255)) && L.flow.v.length === 400 && Math.abs(L.seconds - 12) < 1e-3, `read: ${L.fc.v.length} rows, ${L.pics.length} pictures and ${L.more.length} of another camera, ${L.seconds} s`);
  CHECK(L.fc.v.every((f, i) => f[0] === i * 10 && Math.abs(f[36] - i / 100) < 1e-5), 'every packed row comes out as it went in');
  CHECK(flPower(L.power.v[0]).map(p => [p.name, p.volts, p.amps, p.mah].join()).join('|') === 'motors\' pack,7.41,3.2,12|second pack,5.02,0.41,3', 'the power monitor\'s packs by name');
  const cut = await flParse(bytes.subarray(0, bytes.length - 30)); CHECK(cut.fc.v.length === 1200, 'a log cut short reads up to there');
  let threw = false; try { await flParse(Uint8Array.from({ length: 5000 }, (_, i) => i * 37 & 255)); } catch (e) { threw = true; } CHECK(!threw, 'bytes that are no log don\'t break the reader');

  const C = rtCompile(snap); CHECK(!C.errors.length, 'its program compiles ' + JSON.stringify(C.errors));
  const meta = { began: Date.UTC(2026, 11, 10, 12), program: snap, design: { name: 'Test, "quoted"', channels: ['Front left', 'Front right', 'Rear left', 'Rear right'].map((name, i) => ({ kind: 'esc', min: 1000, max: 2000, name, id: i })) } };
  const files = await flFiles(L, meta, C), zip = new Uint8Array(await new Blob(await flZip(files)).arrayBuffer()), by = n => Buffer.from(files.find(f => f.name === n).data).toString();
  const fc = by('flight-controller.csv').trim().split('\n'), head = fc[0].split(',');
  CHECK(fc.length === 1201 && head.includes('Front left') && head.includes('gyroX_rad_s') && head.slice(-2).join() === 'a,b' && fc.every(r => r.split(',').length === head.length), `flight-controller.csv: ${head.length} named columns`);
  CHECK(by('knobs.csv').split('\n')[0] === 'time_s,arm,throttle,go' && by('knobs.csv').trim().split('\n').length === 5, 'knobs.csv: a row for each change, by name');
  CHECK(/Run\n/.test(by('messages.txt')) && /LiftLab +Stop/.test(by('messages.txt')), 'messages.txt: the commands');
  CHECK(/^time_s,motors' pack V/.test(by('power.csv')), 'power.csv');
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'flog-')), zf = path.join(dir, 'a.zip'); fs.writeFileSync(zf, zip);
  try {
    const py = execFileSync('python3', ['-I', '-c', `import zipfile,sys,zlib,json
z=zipfile.ZipFile(sys.argv[1]); assert z.testzip() is None
p=z.read('camera/00002_0.50s.png'); assert p[:8]==b'\\x89PNG\\r\\n\\x1a\\n'; i=p.index(b'IDAT'); n=int.from_bytes(p[i-4:i],'big'); raw=zlib.decompress(p[i+4:i+4+n]); assert len(raw)==81*60 and raw[1]==50
assert zlib.crc32(p[i:i+4+n])==int.from_bytes(p[i+4+n:i+8+n],'big'); json.loads(z.read('log.json')); more=[n for n in z.namelist() if n.startswith('camera-2/')]; assert len(more)==12 and 'camera-2.csv' in z.namelist(), more; print(len(z.namelist()))`, zf]).toString().trim();
    CHECK(+py === files.length, `the zip opens elsewhere (Python): ${py} files, ${(zip.length / 1024).toFixed(0)} KB, its pictures are PNGs`);
    // The same flight as an MCAP, read by the specification (tools/check_mcap.py checks every record, sum and index of it)
    const mf = path.join(dir, 'flight.mcap'), read = topic => execFileSync('python3', ['-I', path.join(__dirname, 'check_mcap.py'), mf, ...(topic ? [topic] : [])], { maxBuffer: 1 << 28 }).toString().trim();
    fs.writeFileSync(mf, files.find(f => f.name === 'flight.mcap').data);
    const M = JSON.parse(read()), T = M.topics, n = t => T[t] && T[t].messages;
    CHECK(n('/flight_controller') === 1200 && n('/flow_camera') === 400 && n('/rangefinder') === 120 && n('/power') === 24 && n('/camera') === 24 && n('/camera_2') === 12 && n('/camera_exposure') === 24 && n('/messages') === L.words.length && !T['/pi_program'] && M.about.flight.design === 'Test, "quoted"' && BigInt(M.start) >= BigInt(meta.began) * 1000000n,
      `flight.mcap: ${Object.keys(T).length} topics, ${(fs.statSync(mf).size / 1024).toFixed(0)} KB: ${Object.entries(T).map(([t, x]) => t + ' ' + x.messages).join(', ')}`);
    const rows = read('/flight_controller').split('\n').map(l => JSON.parse(l));
    CHECK(rows.length === 1200 && rows.every(([t, m], i) => { const f = L.fc.v[i]; return Math.abs(t - L.fc.t[i]) < 1e-6 && m.step === f[0] && m.state === 'running' && m.sensors.gyro_y_rad_s === f[13] && m.sensors.baro_m === f[24] && m.outputs.front_left === f[32] && m.outputs.rear_right === f[35] && m.show.b === f[37] && Object.keys(m.outputs).length === 4; }), 'its flight controller: every row, to the bit, at its time and by name');
    const kn = read('/knobs').split('\n').map(l => JSON.parse(l)), arm = kn.findIndex(k => k[1].arm === 1);
    CHECK(kn[arm - 1][1].arm === 0 && kn[arm][0] - kn[arm - 1][0] < 0.06 && kn.length < 12 && Math.abs(kn[kn.length - 1][0] - 11.95) < 1e-6, `its knobs: ${kn.length} messages: a change with the value just before it, and the last`);
    const pic = JSON.parse(read('/camera').split('\n')[1])[1]; CHECK(pic.format === 'png' && Buffer.compare(Buffer.from(pic.data, 'hex'), Buffer.from(files.find(f => f.name === 'camera/00002_0.50s.png').data)) === 0 && T['/camera'].schema === 'sensor_msgs/msg/CompressedImage' && T['/messages'].schema === 'rcl_interfaces/msg/Log' && T['/messages'].first.msg === 'Run' && T['/messages'].first.stamp.sec === meta.began / 1000 && T['/power'].first.motors_pack.amps === Math.fround(3.2), 'its pictures are the zip\'s, its messages ROS 2\'s log lines, its packs by name');
    // A long one: several chunks, a topic that starts late, one that never speaks; and an empty one
    const Inner = rosType('test_msgs/Inner', [['uint8', 'k'], ['string', 's']]), W2 = mcapWriter('test'), a = W2.topic('/a', rosType('test_msgs/A', [[Inner, 'one'], ['float32', 'x'], [Inner, 'two'], ['uint8[]', 'raw'], ['int32', 'y']])), late = W2.topic('/late', rosType('test_msgs/Late', [['uint32', 'x']])); W2.topic('/never', Inner);
    for (let i = 0; i < 9000; i++) { W2.message(a, BigInt(i) * 1000n, [[i & 255, 'ä'.repeat(120 + i % 5)], i, [7, ''], Uint8Array.of(1, 2, 3).subarray(0, i & 3), -i]); if (i > 8000 && i % 100 === 0) W2.message(late, BigInt(i) * 1000n, [4e9 + i]); }
    fs.writeFileSync(mf, mcapJoin(await W2.end())); const M2 = JSON.parse(read());
    CHECK(M2.chunks === 3 && M2.topics['/a'].messages === 9000 && JSON.stringify(M2.topics['/a'].last) === JSON.stringify({ one: { k: 8999 & 255, s: 'ä'.repeat(124) }, x: 8999, two: { k: 7, s: '' }, raw: '010203', y: -8999 }) && M2.topics['/late'].messages === 9 && M2.topics['/late'].first.x === 4000008100 && !M2.topics['/never'], `a longer one: ${(fs.statSync(mf).size / 1048576).toFixed(1)} MB in ${M2.chunks} chunks`);
    fs.writeFileSync(mf, mcapJoin(await mcapWriter().end())); CHECK(!Object.keys(JSON.parse(read()).topics).length, 'an empty one');
    const broken = mcapJoin(await W2.end()); broken[broken.length >> 1] ^= 1; fs.writeFileSync(mf, broken); let bad = ''; try { execFileSync('python3', ['-I', path.join(__dirname, 'check_mcap.py'), mf], { stdio: 'pipe' }); } catch (e) { bad = e.stderr.toString().trim().split('\n').pop(); } CHECK(/sum is wrong/.test(bad), 'one bit turned: ' + bad);
  } finally { fs.rmSync(dir, { recursive: true }); }
  const back = await flOpenFile(zip); CHECK(Buffer.compare(Buffer.from(back.bytes), Buffer.from(bytes)) === 0 && back.meta.began === meta.began && back.meta.program.files.tick === snap.files.tick && back.meta.design.name === meta.design.name, 'opened again: the same log, its program and design');
  let why = ''; try { await flOpenFile(new Uint8Array(await new Blob(await flZip([{ name: 'x.txt', data: new Uint8Array(3) }])).arrayBuffer())); } catch (e) { why = e.message; } CHECK(/not a flight log/.test(why), 'another zip: ' + why);
  why = ''; try { await flOpenFile(zip.slice(0, zip.length >> 1)); } catch (e) { why = e.message; } CHECK(/zip/.test(why), 'half a zip: ' + why);

  const P = await logPath(L, C.panel, [1, 0, 0, 0, 1, 0, 0, 0, 1]), at = t => flAt(L.fc.t, t);
  CHECK(P.h[at(1)] < 0.01 && Math.abs(P.h[at(6)] - 1) < 0.03, `height: ${P.h[at(1)].toFixed(3)} m standing, ${P.h[at(6)].toFixed(3)} m of 1 flying`);
  CHECK(Math.abs(P.x[at(11.9)] - 3) < 0.15 && Math.abs(P.y[at(11.9)]) < 0.05, `place: ${P.x[at(11.9)].toFixed(2)} m forward of 3, ${P.y[at(11.9)].toFixed(2)} m aside (the pitching taken out)`);
  const worst = Math.max(...Array.from(P.pitch, (p, i) => Math.abs(p - truth(L.fc.t[i]).pitch * 180 / Math.PI))); CHECK(worst < 1.5, `attitude: within ${worst.toFixed(1)}°`);
  const ev = logInputs(L, C.panel);
  CHECK(ev[0][2] === 'knobs' && ev[0][3].throttle === 0 && ev[1][2] === 'run' && ev.filter(e => e[2] === 'knobs' && e[3].go).length === 1 && ev.some(e => e[2] === 'knobs' && e[3].arm === 1 && Math.abs(e[0] * 0.0005 - 2.05) < 0.06) && ev.every((e, i) => !i || e[0] >= ev[i - 1][0]), `its inputs: ${ev.map(e => e[2] + '@' + (e[0] * 0.0005).toFixed(2)).join(' ')}`);

  const names = rosNames(['Ön sol', 'Front left', 'front-left', 'gyroX_rad_s', '2nd pack', '', '__']).join(' '); CHECK(names === 'on_sol front_left front_left_2 gyro_x_rad_s n2nd_pack n n_2', 'names ROS 2 takes: ' + names);

  if (process.argv[2]) {
    const R = await flParse(new Uint8Array(fs.readFileSync(path.join(process.argv[2], 'flight_log.bin'))));
    CHECK(R.odd === 0 && R.fc.v.length > 300 && R.pi.v.length > 50 && R.knobs.v.length > 100 && R.flow.v.length === 5 && R.mount, `a log from a real dfb_pi reads: ${R.fc.v.length} rows, ${R.seconds.toFixed(1)} s, ${R.odd} odd`);
    CHECK(R.fc.v.every(f => Number.isInteger(f[0]) && f[9] >= 0 && 32 + f[9] + f[10] <= f.length), 'its rows make sense');
    const made = await flFiles(R, {}, null), rf = path.join(process.argv[2], 'flight_log.mcap'); CHECK(made.some(f => f.name === 'pi-program.csv'), 'its tables, without its program');
    fs.writeFileSync(rf, made.find(f => f.name === 'flight.mcap').data); const RM = JSON.parse(execFileSync('python3', ['-I', path.join(__dirname, 'check_mcap.py'), rf]).toString()).topics;
    CHECK(RM['/flight_controller'].messages === R.fc.v.length && RM['/pi_program'].messages === R.pi.v.length && RM['/flow_camera'].messages === 5, `its MCAP: ${Object.entries(RM).map(([t, x]) => t + ' ' + x.messages).join(', ')}`);
  }
  console.log(fails ? `${fails} FAILED` : 'flight log in LiftLab: ok'); process.exit(fails ? 1 : 0);
})();
