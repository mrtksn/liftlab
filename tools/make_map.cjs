#!/usr/bin/env node
'use strict';
// A map file from models and a list of what stands where, as the Map editor would make it: the models read, stood up and made solid by
// LiftLab itself.   node tools/make_map.cjs FOLDER "Name" OUT.liftlab-map.json
// FOLDER/layout.json: { objects: { name: { file, middle: [x, y, z] of its base in the file } }, layout: [{ name, x, y, turn [deg] }],
// start: [x, y, turn] (where the map's 0, 0 is, and which way it looks; 0, 0, 0 if left out) }
const fs = require('fs'), path = require('path'), { serve, launch } = require('./browser.cjs');
const [dir, name, out] = process.argv.slice(2);
if (!out) { console.error('node tools/make_map.cjs FOLDER "Name" OUT.liftlab-map.json'); process.exit(2); }
const plan = JSON.parse(fs.readFileSync(path.join(dir, 'layout.json'), 'utf8')), files = Object.fromEntries(Object.values(plan.objects).map(o => [o.file, fs.readFileSync(path.join(dir, o.file)).toString('base64')]));
(async () => {
  const server = serve(); await new Promise(r => server.listen(0, '127.0.0.1', r)); const browser = await launch();
  try {
    const page = await browser.newPage(); page.on('pageerror', e => { throw e; });
    await page.goto('http://127.0.0.1:' + server.address().port); await page.waitForFunction(() => fleet.ready && maps.ready);
    const made = await page.evaluate(async ({ plan, files, name }) => {
      await mapSelect('open'); const [x0, y0, t0] = plan.start || [0, 0, 0], a = -t0 * D2R, slug = s => s.toLowerCase().replace(/[^a-z0-9]+/g, '-'), id = s => slug(name) + '-' + slug(s), seen = {};
      for (const [k, o] of Object.entries(plan.objects)) worldObjects.files.set(id(k), { id: id(k), name: k + '.glb', files: [{ name: o.file, data: Uint8Array.from(atob(files[o.file]), c => c.charCodeAt(0)).buffer }] });
      for (const { name: k, x, y, turn } of plan.layout) {
        const [mx, my, mz] = plan.objects[k].middle, c = Math.cos(turn * D2R), s = Math.sin(turn * D2R), X = x + c * mx - s * my - x0, Y = y + s * mx + c * my - y0, { base, size } = standModel(await parseModel(worldObjects.files.get(id(k))), 'y'), n = seen[k] = (seen[k] || 0) + 1;
        const o = { id: id(k) + '-' + n, name: n > 1 ? `${k} ${n}` : k, fileId: id(k), pos: [Math.cos(a) * X - Math.sin(a) * Y, Math.sin(a) * X + Math.cos(a) * Y, mz + (plan.objects[k].lift || 0)], yaw: ((turn - t0 + 540) % 360) - 180, roll: 0, pitch: 0, scale: 1, units: 'm', up: 'y', detail: 'fine', collision: 'mesh', size, boxes: [], g: null };
        objGroup(o); showModel(o, base); worldObjects.list.push(o); worldObjSolidify(o);
      }
      const m = await mapCollect(name), size = m.world.objects.map(o => [o.name, (o.triangles?.length || 0) / 9, o.boxes.length / 6]);
      for (const o of m.world.objects) o.triangles = o.triangles?.map(v => +v.toFixed(4));   // (a tenth of a millimetre)
      return { size, json: JSON.stringify({ format: MAP_FORMAT, version: 1, ...m, files: m.files.map(f => ({ id: f.id, name: f.name, files: f.files.map(a => ({ name: a.name, data: mapEncode(a.data) })) })) }) };
    }, { plan, files, name });
    fs.writeFileSync(out, made.json + '\n'); console.table(made.size.map(([object, triangles, boxes]) => ({ object, triangles, boxes }))); console.log(out, (made.json.length / 1e6).toFixed(1) + ' MB');
  } finally { await browser.close(); server.close(); }
})().catch(e => { console.error(e); process.exit(1); });
