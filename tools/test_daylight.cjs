#!/usr/bin/env node
'use strict';
// Daylight in the page: the switch, the slider and its marks, the weather, what the environment does, the plain view when
// it is off or a design is edited, and that no flight and no sensor's picture changes with it.   docs/daylight.md
const assert = require('assert'), { serve, launch, flying } = require('./browser.cjs'), server = serve();
(async () => {
  await new Promise(r => server.listen(0, '127.0.0.1', r)); let browser;
  try {
    browser = await launch({ args: ['--enable-gpu'] });
    const open = async (o = {}) => {
      const ctx = await browser.newContext({ viewport: { width: 1500, height: 950 }, ...o }), page = await ctx.newPage(); page.errors = [];
      page.on('pageerror', e => page.errors.push(e.stack)); page.on('console', m => { if (/THREE|WebGL|shader/i.test(m.text()) && m.type() !== 'log') page.errors.push(m.text().slice(0, 900)); });
      await page.route(/goatcounter|gc\.zgo/, r => r.abort()); await page.addInitScript(flying);
      page.go = async () => { await page.goto('http://127.0.0.1:' + server.address().port); await page.waitForFunction(() => fleet.ready && brt.ready && (day.now || !view.day)); }; await page.go(); return page;
    };
    // The mean colour of a patch of the view [0 to 1 of its width and height, from the top left]
    const patch = (page, x0, y0, x1, y1) => page.evaluate(([x0, y0, x1, y1]) => {
      dayFrame(0); renderer.render(scene, camera); const g = renderer.getContext(), W = g.drawingBufferWidth, H = g.drawingBufferHeight, w = Math.floor((x1 - x0) * W), h = Math.floor((y1 - y0) * H), p = new Uint8Array(4 * w * h), m = [0, 0, 0];
      g.readPixels(Math.floor(x0 * W), Math.floor((1 - y1) * H), w, h, g.RGBA, g.UNSIGNED_BYTE, p); for (let i = 0; i < p.length; i++) if (i % 4 < 3) m[i % 4] += p[i]; return m.map(v => v / (w * h) / 255);
    }, [x0, y0, x1, y1]);
    const lum = c => 0.21 * c[0] + 0.72 * c[1] + 0.07 * c[2], settle = page => page.evaluate(() => { day.now = null; }).then(() => page.waitForTimeout(150)), pressed = (page, sel) => page.locator(sel).getAttribute('aria-pressed');
    const plain = page => page.evaluate(() => ({ live: day.live, sky: $('.view').dataset.sky || null, group: dayG.visible, fog: !!scene.fog, casts: sunLight.castShadow, sun: [sunLight.intensity, sunLight.color.getHex(), ...sunLight.position.toArray()], sky2: [hemiLight.intensity, hemiLight.color.getHex(), hemiLight.groundColor.getHex(), ...hemiLight.position.toArray()], clear: '#' + renderer.getClearColor(new THREE.Color()).getHexString(), is: tok('--viewport'), wall: mats.bldg === dayWall, far: perspCam.far }));
    const isPlain = (p, why) => assert(!p.live && !p.sky && !p.group && !p.fog && !p.casts && p.clear === p.is && !p.wall && p.far === 200 && JSON.stringify([p.sun, p.sky2]) === JSON.stringify([[0.75, 0xffffff, 3, -4, 6], [0.85, 0xffffff, 0x707070, 0, 1, 0]]), `${why}: ${JSON.stringify(p)}`);

    const settings = async () => {
      const page = await open(); assert(await page.evaluate(() => day.live && dayG.visible), 'on at first');
      await page.locator('#tSettings').click(); assert(await page.locator('#dayCtl').isVisible()); assert.strictEqual(await page.locator('[data-day-mark]').count(), 8);
      // The marks and the slider
      await page.locator('[data-day-mark=golden]').click(); assert.match(await page.locator('#dayNow').textContent(), /^18:\d\d · Golden hour$/); assert.strictEqual(await pressed(page, '[data-day-mark=golden]'), 'true'); assert(await page.locator('.day-tick.is-on[data-day-tick=golden]').count() === 1);
      const golden = +await page.locator('#dayHour').inputValue(); await page.locator('#dayHour').focus(); await page.keyboard.press('ArrowLeft'); assert.strictEqual(+await page.locator('#dayHour').inputValue(), golden - 5, 'the arrow keys'); assert.strictEqual(await pressed(page, '[data-day-mark=golden]'), 'false');
      { const b = await page.locator('#dayHour').boundingBox(); await page.mouse.click(b.x + b.width / 2, b.y + b.height / 2); assert(Math.abs(await page.evaluate(() => day.hour) - 12) < 0.3, 'the middle of the slider is noon'); }
      // By day the sky is light and blue, at the golden hour warm, at night dark
      await page.evaluate(() => { vsOpen(false); running = false; applyTerrain('open', 1); setLayers({ viewctl: false }); cam.el = 0.02; cam.dist = 5; daySet({ weather: 'clear' }); });
      const at = async h => { await page.evaluate(h => daySet({ hour: h }), h); await settle(page); return { sky: await patch(page, 0.42, 0.02, 0.98, 0.25), ground: await patch(page, 0.4, 0.75, 0.6, 0.98), tone: await page.evaluate(() => $('.view').dataset.sky) }; };
      const noon = await at(12), gold = await at(golden / 60), night = await at(0);
      assert(noon.sky[2] > noon.sky[0] + 0.15 && noon.tone === 'light', 'a blue sky ' + JSON.stringify(noon)); assert(gold.sky[0] - gold.sky[2] > noon.sky[0] - noon.sky[2] + 0.2, 'a golden one ' + JSON.stringify(gold)); assert(lum(night.sky) < 0.25 * lum(noon.sky) && lum(night.ground) < 0.6 * lum(noon.ground) && night.tone === 'dark', 'a dark one ' + JSON.stringify(night));
      // Off: the plain view. On again, and after a reload: the hour and the weather as they were
      await page.evaluate(() => daySet({ hour: 6, weather: 'fog' })); await page.locator('#tSettings').click(); await page.locator('#setPaneView [data-key=day]').click(); await page.waitForTimeout(150); assert(await page.locator('#dayCtl').isHidden()); isPlain(await plain(page), 'off');
      await page.go(); isPlain(await plain(page), 'off after a reload'); await page.evaluate(() => setLayers({ day: true })); await page.waitForTimeout(150); assert.deepStrictEqual(await page.evaluate(() => [day.live, day.hour, day.weather]), [true, 6, 'fog'], 'kept');
      // Editing a design: plain, unless told otherwise. The Drone only preset is without
      await page.evaluate(() => setEditMode(true)); await page.waitForTimeout(150); isPlain(await plain(page), 'in Edit'); await page.evaluate(() => daySet({ plainEdit: false })); await page.waitForTimeout(150); assert(await page.evaluate(() => day.live && !day.rain.visible), 'daylight in Edit, asked for');
      await page.evaluate(() => { daySet({ plainEdit: true }); setEditMode(false); }); await page.waitForTimeout(150); assert(await page.evaluate(() => day.live), 'back after Edit'); await page.evaluate(() => setLayers(SHOW_PRESETS['Drone only']())); await page.waitForTimeout(150); isPlain(await plain(page), 'Drone only');
      assert.deepStrictEqual(page.errors, []); await page.context().close(); console.log('settings: the slider, its marks, kept over a reload, plain when off and in Edit');
    };
    const weather = async () => {
      const page = await open(); await page.evaluate(() => { applyTerrain('open', 1); cam.el = 0.1; cam.dist = 5; daySet({ hour: 12, weather: 'auto' }); vsOpen(true, 'view'); });
      const set = async (e, w = 'auto', hum = 50) => { await page.evaluate(([e, w, hum]) => { Object.assign(envr, { ...DEFAULT_ENVIRONMENT, ...e, fields: [{ name: 'humidity', unit: '%', expr: String(hum) }] }); day.humT = 0; daySet({ weather: w }); }, [e, w, hum]); await settle(page); return page.evaluate(() => ({ is: day.now.weather, rain: day.rain.visible, snow: day.snow.visible, wet: day.wetted, snowed: day.snowed, tail: dayFallU.fTail.value.toArray(), fog: scene.fog.density, off: day.off.slice() })); };
      const dry = await set({}), rain = await set({ wind: 8, windDir: 90 }, 'auto', 88), cold = await set({ ambient: -4 }, 'rain'), storm = await set({ wind: 11 }, 'auto', 88), fog = await set({}, 'auto', 97);
      assert(dry.is === 'cloudy' && !dry.rain && !dry.snow, 'the usual map'); assert(rain.is === 'rain' && rain.rain && rain.wet === 1, 'humid: rain'); assert(Math.abs(rain.tail[1]) > 0.8 * Math.abs(rain.tail[2]) && Math.abs(rain.tail[0]) < 0.3 * rain.tail[1], 'the rain leans with the wind ' + rain.tail);
      assert(!cold.rain && cold.snow && cold.snowed === 1, 'cold: it settles as snow'); assert(storm.is === 'storm' && fog.is === 'fog' && fog.fog > 8 * dry.fog, 'storm and fog'); await page.waitForTimeout(600); assert.match(await page.locator('#dayFrom').textContent(), /^Fog now\. From the map: wind 0 m\/s, humidity 97 %, 25 °C, light 1\./);
      const light = lum(await (set({}), patch(page, 0.3, 0.8, 0.5, 0.98))); await set({ light: 0 }); assert(lum(await patch(page, 0.3, 0.8, 0.5, 0.98)) < 0.5 * light, 'Light at 0 is dark');
      // The clouds go with the wind, at the simulation's speed; paused, all of it stands
      await set({ wind: 10 }); await page.evaluate(() => { running = true; }); const c0 = await page.evaluate(() => day.off[0]); await page.waitForTimeout(400); assert.notStrictEqual(await page.evaluate(() => day.off[0]), c0, 'the clouds move'); await page.evaluate(() => { running = false; }); await page.waitForTimeout(80);
      const s0 = await page.evaluate(() => [day.t, ...day.off]); await page.waitForTimeout(250); assert.deepStrictEqual(await page.evaluate(() => [day.t, ...day.off]), s0, 'paused, they stand');
      await page.locator('#dayEnv').click(); assert(await page.locator('#paneWorldEnvironment').isVisible(), 'Environment opens');
      // Each weather draws on each map, from every camera, through the onboard one too
      for (const map of ['parkour', 'city']) { await page.evaluate(m => { applyTerrain(m, 1); running = true; const c = cfg.comps.find(x => x.type === 'mass' && !x.battery) || cfg.comps.find(x => x.type === 'mass'); c.camera = { ...CAMERA_DEFAULTS, lens: m === 'city' ? 'equidistant' : 'rect' }; }, map); for (const w of ['clear', 'overcast', 'rain', 'storm', 'snow']) await page.evaluate(w => { daySet({ weather: w, hour: 24 * Math.random() }); setProjection(w === 'rain' ? 'ortho' : 'persp'); }, w).then(() => page.waitForTimeout(120)); }
      assert.deepStrictEqual(page.errors, []); await page.context().close(); console.log('weather: from the map and picked, wind, cold, light, clouds that stop with the simulation');
    };
    const flight = async () => {
      // The same flight, twice plain (it repeats itself) and once in a storm at night, drawn as it goes; and the picture its
      // floor camera is given. In one piece: a pause in it would let the page's clock in
      const page = await open(), r = await page.evaluate(async () => {
        await testLift('quadx', 0.4); running = false; daySet({ hour: 0, weather: 'storm' });
        let pics = []; const given = spacePicture; spacePicture = (p, ms) => { pics.push(Array.from(p.grey)); given(p, ms); };
        const shot = () => [[[0, 0, 3], [4, 1, 0]], [[2.4, 0.4, 1.2], [2.4, 0.4, 0]]].flatMap(([from, to]) => { const rt = new THREE.WebGLRenderTarget(64, 48), c = new THREE.PerspectiveCamera(90, 4 / 3, 0.01, 60), d = new Uint8Array(4 * 64 * 48); c.position.set(...from); c.up.set(1, 0, 0); c.lookAt(...to); c.updateMatrixWorld(); onboardHideAids(true, true); drone.visible = false; dayPlain(() => { renderer.setRenderTarget(rt); renderer.clear(); renderer.render(scene, c); renderer.readRenderTargetPixels(rt, 0, 0, 64, 48, d); }); renderer.setRenderTarget(null); drone.visible = true; onboardHideAids(false); return Array.from(d); });
        const light = () => JSON.stringify([scene.fog?.density, renderer.getClearColor(new THREE.Color()).getHex(), sunLight.intensity, sunLight.castShadow, hemiLight.intensity, grid.material.opacity]);
        const fly = on => {
          setLayers({ day: on }); daySwitch(); doReset(); simLaunch(); let top = 0; pics = [];
          for (let k = 0; k < 260; k++) { fleetStep(100); top = Math.max(top, S.p[2]); if (k % 5 === 0) { daySwitch(); fleetScene(); dayFrame(0.016); renderer.render(scene, camera); } }
          const was = light(), d = shot(); return { live: day.live, top, S: [S.t, ...S.p, ...S.v, ...S.q, ...S.w], d, pics, back: light() === was };
        };
        const flown = [fly(false), fly(false), fly(true)];
        // Another drone in the picture, and a wall the view looks through, at each kind of hour (no grid: a sensor gets none)
        const first = fleet.selected.id, other = fleetCreate('hex'); running = false; withDrone(other, () => { S.p = [2.4, 0.4, 0.4]; }); fleetSelect(first); cam.dist = 14; cam.el = 0.05;
        const views = [[false, 12, 'clear'], [true, 12, 'clear'], [true, 0, 'storm'], [true, 18.2, 'snow']].map(([on, hour, weather]) => { setLayers({ day: on }); daySet({ hour, weather }); daySwitch(); fleetScene(); fleetScene(); dayFrame(0.016); return shot(); });
        return [...flown, views];
      });
      const [a, b, storm, views] = r; assert(a.top > 0.4 && !a.live && storm.live, 'it flew ' + a.top); assert.deepStrictEqual(b.S, a.S, 'a plain flight doesn\'t repeat itself: nothing to compare with'); assert.deepStrictEqual(storm.S, a.S, 'the flight changed'); assert(storm.back, 'daylight wasn\'t put back after the plain picture');
      assert(a.pics.length > 5); assert.deepStrictEqual(storm.pics, a.pics, 'the floor camera sees the daylight'); assert.deepStrictEqual(storm.d, a.d); assert(views[0].filter((v, i) => v !== a.d[i]).length > 300, 'the other drone isn\'t in the picture');
      for (const [i, v] of views.entries()) assert.strictEqual(Math.max(...v.map((x, k) => Math.abs(x - views[0][k]))), 0, 'daylight in the plain picture ' + i); assert.deepStrictEqual(page.errors, []); await page.context().close(); console.log('flight: the same to the last digit, and so is what its floor camera sees');
    };
    const themes = async () => {
      for (const o of [{ colorScheme: 'dark' }, { viewport: { width: 390, height: 844 }, hasTouch: true }]) {
        const page = await open(o); assert(await page.evaluate(() => day.live && day.theme === (matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light'))); await page.evaluate(() => vsOpen(true, 'view')); await page.waitForTimeout(150);
        assert(await page.evaluate(() => { const p = $('#dayCtl').getBoundingClientRect(); return [...$('#dayCtl').querySelectorAll('button,.day-track')].every(b => { const r = b.getBoundingClientRect(); return r.left >= p.left - 1 && r.right <= p.right + 1; }); }), 'the controls fit');
        if (o.colorScheme) { const a = await page.evaluate(() => dayU.dPave.value.toArray()); await page.emulateMedia({ colorScheme: 'light' }); await page.waitForTimeout(250); assert.notDeepStrictEqual(await page.evaluate(() => dayU.dPave.value.toArray()), a, 'the other theme\'s colours'); }
        assert.deepStrictEqual(page.errors, []); await page.context().close();
      }
      console.log('themes: light and dark have their own colours; it fits a phone');
    };
    await Promise.all([settings(), weather(), flight(), themes()]);
  } finally { await browser?.close(); server.close(); }
})().catch(e => { console.error(e); process.exit(1); });
