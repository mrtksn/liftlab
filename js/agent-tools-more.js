'use strict';
// The rest of the agent's tools (agent-tools.js has the core ones): everything else the page shows or lets you do, so
// the agent sees and works what you do: the health of every part, the actuators, the sensors, the airframe check and
// mass, the links, the logs, the sticks and the poke, the view, saved designs, undo, the things to pick up, its own
// triggers. Two more are off until Settings turn them on: looking at the view (a picture, for a model that can see)
// and running its own JavaScript in the page.

const rnd = (x, d = 3) => (typeof x === 'number' && isFinite(x) ? +x.toFixed(d) : x);
const rndA = (a, d = 3) => (Array.isArray(a) ? a.map(x => rnd(x, d)) : a);
const CTRLS = Object.keys(LL_DEFAULTS.viewButtons.flight).filter(a => LL_DEFAULTS.viewButtons.flight[a].stick);

Object.assign(AGENT_TOOLS, {
  get_health: { desc: 'Every motor, joint and the battery: the true state (working, stopped, prop broken, thrust lost, jammed, limp; cut, cells lost), the temperature and its limit, what the drone\'s sensors read, and what happened.',
    params: obj({}),
    run: () => {
      const b = battCfg();
      const motors = actuators().map(c => {
        const s = hs.get(c.id) || {}, r = hread.m.get(c.id) || {};
        return { id: c.id, name: c.name, state: s.prop ? 'prop broken' : s.dead ? 'stopped' : s.loss > 0.004 ? `lost ${Math.round(s.loss * 100)}% thrust` : (motorSays(c) || {}).text || 'working', cause: s.cause || undefined,
          temp_C: rnd(s.T, 1), limit_C: c.tmaxC ?? 120, health_pct: c.health, sensor_temp_C: rnd(r.temp, 1), esc_current_A: rnd(r.amps, 1) };
      });
      const turning = joints().map(j => { const s = hs.get(j.id) || {}, st = jst.get(j.id) || {};
        return { id: j.id, name: j.name, state: s.limp ? 'limp' : s.jam != null ? 'jammed' : (motorSays(j) || {}).text || 'working', angle_deg: rnd((st.th || 0) * R2D, 1) }; });
      return {
        motors, joints: turning,
        battery: { state: hb.cut ? 'cut out' : hb.cellsLost ? `${hb.cellsLost} cells lost` : hb.fade > 0.005 ? `worn ${Math.round(hb.fade * 100)}%` : 'working', charge_pct: Math.round(100 * Math.max(0, S.batt.soc ?? 1)), volts: rnd(S.battV, 2), temp_C: rnd(hb.T, 1), limit_C: b.tmaxC, cells: b.cells,
          sensors: { volts: rnd(hread.b.V, 2), amps: rnd(hread.b.I, 1), temp_C: rnd(hread.b.temp, 1) } },
        link_to_ground: linkLost() ? 'lost' : 'working',
        events: (sup.log || []).slice(0, 10).map(l => `${rnd(l.t, 1)} s: ${l.msg}`) };
    } },
  get_actuators: { desc: 'What each motor and joint is doing now: a motor\'s commanded and real thrust [N], throttle, prop speed [rad/s], current [A], and whether it is at its limit; what a joint\'s motor is sent, its real angle [deg], speed [rpm] and torque.',
    params: obj({}),
    run: () => ({
      motors: actuators().map(c => { const st = act.get(c.id) || {}, asked = thrustAsked(c); return { id: c.id, name: c.name, thrust_cmd_N: rnd(asked, 2), thrust_N: rnd(st.T * motorEff(c), 2), max_N: c.tmax, throttle: rnd(st.u), rpm: rnd((st.Omega || 0) * 60 / (2 * Math.PI), 0), current_A: rnd(st.i, 1), at_limit: asked >= c.tmax * 0.98, pusher: !!c.push, spin: c.spin }; }),
      joints: joints().map(j => { const st = jst.get(j.id) || {}; return { id: j.id, name: j.name, mode: j.mode, sent: (a => Number.isFinite(a.v) ? rnd(a.v, 1) + ' ' + a.unit : 'let go')(jointAsked(j)), real_deg: rnd((st.th || 0) * R2D, 1), rpm: rnd((st.rate || 0) * 30 / Math.PI, 1), torque_Nm: rnd(st.tq), ...(motorTurns(j) === 'range' ? { range_deg: jointSpan(j) } : {}) }; }),
    }) },
  get_sensors: { desc: 'Each sensor\'s latest reading.',
    params: obj({}),
    run: () => allSensors().map(c => { const rt = sens.get(c.id), L = rt && rt.latest; const o = { id: c.id, kind: c.kind, name: c.name };
      if (L) for (const [k, v] of Object.entries(L)) if (typeof v === 'number' || Array.isArray(v)) o[k] = Array.isArray(v) ? rndA(v) : rnd(v); return o; }) },
  get_envelope: { desc: 'The design check in full: the verdict and why, the control headroom beyond hover on each axis (both sides), or for a robot that drives how fast and how steep it goes and what each wheel carries, and the mass properties (true mass, mass on cables, thrust to weight, centre of mass, what the controller believes, inertia).',
    params: obj({}),
    run: () => {
      const r = envRes || {}, mp = cfg.comps.filter(c => c.type === 'hang').reduce((s, c) => s + c.mass, 0);
      const D = r.drive, drive = D && { speed_ms: rnd(D.speed, 2), sideways_ms: rnd(D.side, 2), turn_dps: rnd(D.turn * R2D, 0), slope_deg: rnd(D.climb * R2D, 1), slope_ends_as: DRIVE_ENDS[D.ends] || null, on_the_ground: D.points.map(p => ({ part: p.c?.name || 'frame', load_n: rnd(p.load, 2) })) };
      return { verdict: r.verdict, title: r.title, why: r.why, ...(drive ? { drives: drive } : {}), axes: r.k, headroom: r.head && r.labels ? Object.fromEntries(r.labels.map((l, i) => [l, { minus: rnd(r.head[i][0]), plus: rnd(r.head[i][1]) }])) : null, weak: r.weak,
        mass: { check_assumes_all_cables_carried: true, rigid_kg: rnd(truth.m), on_cables_kg: rnd(mp), thrust_to_weight: rnd(actuators().reduce((s, c) => s + c.tmax * motorEff(c), 0) / ((truth.m + mp) * G), 2),
          cog_from_hub_m: rndA(truth.c), controller_cog_error_mm: rnd(nrm(sub(truth.c, model.c)) * 1000, 0), controller_rigid_mass_error_g: rnd((model.m - truth.m) * 1000, 0), inertia_kgm2: [truth.J[0], truth.J[4], truth.J[8]].map(x => rnd(x, 5)) } };
    } },
  get_links: { desc: 'The ways the ground and the real drone reach each other, best first: each link\'s kind, settings, ports and whether it is on.',
    params: obj({}),
    run: () => ({ kinds: Object.fromEntries(Object.entries(LINK_KINDS).map(([k, K]) => [k, K.label])), links: groundLinks() }) },
  get_events: { desc: 'Everything logged lately, newest first: the parts and the cargo (up to 40 lines).', params: obj({ n: { type: 'integer' } }), run: a => agentEvents(clamp(num(a.n, 20), 1, 40)) },

  stick: { desc: 'Hold flight keys for some seconds, as you would on the keyboard: fwd, back, left, right (from the heading), up, down, yawL, yawR. What they do is the program\'s. Runs the simulation for that time and reports.',
    params: obj({ controls: { type: 'array', items: { type: 'string', enum: CTRLS } }, seconds: { type: 'number' }, level: { type: 'string', enum: ['gentle', 'normal', 'sport'] } }, ['controls', 'seconds']),
    run: async a => {
      if (a.level) setPilotLevel(a.level);
      const cs = (a.controls || []).filter(c => CTRLS.includes(c)); for (const c of cs) press(c, 'agent');
      try { return await agentRun(clamp(num(a.seconds, 1), 0.1, 30), {}); } finally { for (const c of cs) release(c, 'agent'); }
    } },
  poke: { desc: 'Poke the drone: a random spin and shove, as the Poke button (strength 0..1: up to 12 rad/s and 3 m/s).', params: obj({ strength: { type: 'number' } }),
    run: a => { if (S.crashed) throw new Error('crashed: reset first'); const k = pokeHit(clamp(num(a.strength, 0.5), 0, 1)); return { spin_rad_s: rnd(k.spin, 1), shove_m_s: rnd(k.push, 1) }; } },
  set_view: { desc: 'The 3D view: camera (top, front, right, back, left, bottom, iso), projection (persp, ortho), follow the drone, chase camera, and what it draws (layers: thrust, weight, wind, lift, drag, torque, rtorque, ntorque, spin, servo, cog, beam, air, trail, target, heading, onboard (the camera\'s picture over the view, else in the Ground tab), ground (the ground map over the view, else in the Navigation tab), grid, shadow, readouts, legend, day (daylight and weather)). With day on: hour, the time of day (0 to 24), and weather (auto: from the map\'s environment, or one of the list). They change the picture only, never the flight.',
    params: obj({ camera: { type: 'string', enum: ['top', 'front', 'right', 'back', 'left', 'bottom', 'iso'] }, projection: { type: 'string', enum: ['persp', 'ortho'] }, follow: { type: 'boolean' }, chase: { type: 'boolean' }, layers: { type: 'object' }, hour: { type: 'number' }, weather: { type: 'string', enum: ['auto', ...Object.keys(DAY_DEF.weathers)] } }),
    run: a => {
      if (a.hour != null || a.weather != null) daySet({ hour: a.hour, weather: a.weather });
      if (a.camera) snapView(a.camera); if (a.projection) setProjection(a.projection);
      if (a.follow != null && a.follow !== view.follow) vbDo('follow'); if (a.chase != null && a.chase !== view.chase) vbDo('chase');
      if (a.layers) setLayers(Object.fromEntries(Object.entries(a.layers).filter(([k]) => LAYERS.some(L => L.key === k))));
      return { follow: view.follow, chase: view.chase, layers: Object.fromEntries(LAYERS.map(L => [L.key, view[L.key]])), hour: +day.hour.toFixed(2), weather: day.weather };
    } },
  set_frame_shape: { desc: 'The frame\'s shape: aero "prism" (a box: a hub or a plate the parts are fixed to; its size [x, y, z] m) or "wing" (lift and drag), and for a wing its span, chord, thick(ness) [m] and inc(idence) [deg]. Its mass: set_frame frame_mass.',
    params: obj({ aero: { type: 'string', enum: ['prism', 'wing'] }, size: { type: 'array', items: { type: 'number' } }, span: { type: 'number' }, chord: { type: 'number' }, thick: { type: 'number' }, inc: { type: 'number' } }),
    run: a => { setFrameShape({ ...frameShapeOf(), ...Object.fromEntries(Object.entries(a).filter(([, v]) => v != null)) }); renderFrameShape(); undoKey = null; recomputeProps(); cPts = contactPoints(); rebuildDrone(); refreshEnvelope(); renderMass(); save(); return frameShapeOf(); } },

  designs: { desc: 'Saved designs: list them, save the selected drone under a name (it becomes the name of the drone; over the design of that name if there is one), open one (by name or id; it takes the place of the selected drone, and it can be undone), undo or redo an airframe change, share (a link with the whole design in it), or open_shared (a link or code someone shared).',
    params: obj({ action: { type: 'string', enum: ['list', 'save', 'open', 'undo', 'redo', 'share', 'open_shared'] }, name: { type: 'string' }, id: { type: 'string' }, code: { type: 'string' } }, ['action']),
    run: async a => {
      if (a.action === 'list') return { current: designs.name || null, designs: designs.list.map(d => ({ id: d.id, name: d.name, saved: new Date(d.savedAt).toISOString().slice(0, 16) })) };
      if (a.action === 'share') { const code = await designCode(a.name || designs.name || 'Untitled design'); return { link: shareBase() + '#' + SHARE_KEY + code, code_length: code.length }; }
      if (a.action === 'open_shared') { const ok = await openDesignCode(a.code || '', 'a shared code'); return ok ? { opened: designs.name, parts: cfg.comps.length } : { error: 'the person chose to keep the airframe on screen' }; }
      if (a.action === 'undo') { undoStep(); return { undone: true }; } if (a.action === 'redo') { redoStep(); return { redone: true }; }
      if (a.action === 'save') { const r = await saveDesign(undefined, a.name ? { name: a.name, over: designs.list.find(d => d.name === a.name)?.id || null } : {}); if (!r) throw new Error('it could not be saved: ' + $('#designNote').textContent); return { saved: r.name }; }
      const d = designs.list.find(x => x.id === a.id || x.name === a.name); if (!d) throw new Error('no such design (list them)');
      openDesign(d); return { opened: d.name, parts: cfg.comps.map(partBrief) };
    } },
  cargo_items: { desc: 'The things to pick up on the map (when the airframe has a latch): list them, or set the whole list (up to 8): each { name, mass [kg], size [x,y,z m], at [x,y] from the start point }. They move there at the next reset.',
    params: obj({ items: { type: 'array', items: { type: 'object' } } }),
    run: a => { if (a.items) { cargoWorld.items = a.items.slice(0, 8).map((it, i) => ({ name: String(it.name || 'Parcel ' + (i + 1)), mass: Math.max(0.001, +it.mass || 0.2), size: (it.size || [0.1, 0.1, 0.08]).map(v => Math.max(0.005, +v || 0.05)), at: (it.at || [1, 0]).map(v => +v || 0) })); cargoWorldSave(); if (typeof cargoItemsBuild === 'function') cargoItemsBuild(); }
      return { items: cargoWorld.items, loose_now: cargo.loose.map(L => ({ name: L.name, at: rndA(L.p), mass: rnd(L.m) })) }; } },
  triggers: { desc: 'Your triggers (they ask you when something happens): list them, add one, change one (by id), or delete one. Kinds: crash, battery (value %), far (value m), tilt (value deg), program, every (value s), expr (expr: a condition over the telemetry fields, e.g. "alt < 0.5 && flying"). Fields: msg (what to tell you), gap [s], keepFlying, on.',
    params: obj({ action: { type: 'string', enum: ['list', 'add', 'change', 'delete'] }, id: { type: 'string' }, kind: { type: 'string', enum: Object.keys(TRIGGER_KINDS) }, value: { type: 'number' }, expr: { type: 'string' }, msg: { type: 'string' }, gap: { type: 'number' }, keepFlying: { type: 'boolean' }, on: { type: 'boolean' } }, ['action']),
    run: a => {
      const pub = T => ({ id: T.id, kind: T.kind, value: T.value, expr: T.kind === 'expr' ? T.expr : undefined, msg: T.msg, gap: T.gap, keepFlying: !!T.keepFlying, on: T.on, fired: T.fired });
      if (a.action === 'list') return agent.triggers.map(pub);
      if (a.action === 'delete') { const T = agent.triggers.find(x => x.id === a.id); if (!T) throw new Error('no such trigger'); agent.triggers = agent.triggers.filter(x => x !== T); const th = agent.threads.find(t => t.kind === 'trigger' && t.triggerId === T.id); if (th && th !== agent.turn) threadDelete(th.id); agentSave(); if (typeof agentRender === 'function' && aiUi.view === 'list') agentRender(); return { deleted: T.id }; }
      let T = a.action === 'add' ? null : agent.triggers.find(x => x.id === a.id);
      if (a.action === 'change' && !T) throw new Error('no such trigger');
      if (!T) { if (agent.triggers.length >= 12) throw new Error('12 triggers at most'); T = { id: 't' + Date.now().toString(36), kind: 'crash', value: null, expr: '', msg: '', gap: 10, keepFlying: false, on: true, fired: 0, last: -1e9, was: false }; agent.triggers.push(T); }
      for (const k of ['kind', 'value', 'expr', 'msg', 'gap', 'keepFlying', 'on']) if (a[k] != null) T[k] = a[k];
      if (T.value == null && TRIGGER_KINDS[T.kind].value != null) T.value = TRIGGER_KINDS[T.kind].value;
      if (T.kind === 'expr' && !triggerTest(T)) { const err = triggerFn.get(T.id).err; if (a.action === 'add') agent.triggers = agent.triggers.filter(x => x !== T); throw new Error('the expression: ' + err); }
      T.was = false; agentSave(); const th = threadForTrigger(T); th.title = triggerText(T); agentSaveThreads(); return pub(T);
    } },

  look: { desc: 'Look at the 3D view as it is now: a picture of the simulator\'s view (only when Settings say the model can see images). Set the view first (set_view) to look from a side or from above.',
    params: obj({}),
    run: () => {
      if (!agent.cfg.canSee) throw new Error('the person hasn\'t said this model can see images (AI tab, Settings)');
      renderer.render(scene, camera);
      const src = renderer.domElement, all = src.getBoundingClientRect(), part = vpEl.parentElement.getBoundingClientRect(), k = src.width / all.width, W = part.width * k, H = part.height * k, w = Math.round(Math.min(768, W)), h = Math.round(H * w / W), cv = document.createElement('canvas'); cv.width = w; cv.height = h;
      cv.getContext('2d').drawImage(src, (part.left - all.left) * k, (part.top - all.top) * k, W, H, 0, 0, w, h);   // (the part the panels leave free)
      return { text: 'The view is attached as an image after this.', __image: cv.toDataURL('image/jpeg', 0.75) };
    } },
  get_jobs: { desc: 'The person\'s own jobs in this design: functions (or installed programs) that run beside the flight program on the Pi or the ground computer, take values, give values, and may set the flight program\'s controls. Each with its code, where it runs, what it gives now and what is wrong. Also every value a job can take (id: what it is), the controls one may set, and the library\'s ready ones.',
    params: obj({}),
    run: () => {
      const P = jobsHere().P; if (!P) return { error: 'this design has no flight program' };
      return { jobs: jobsOwn().map(j => { const l = jobLive(j.id), st = jobStandIn(j.id); return { ...jobRaw(j.own), code: j.own.fn ? jobProgram().files[j.own.fn] : undefined, on: j.own.on, runs_on: spotName(jobAt(j.id)), stand_in: st ? spotName(st) : null, gives_now: l?.gives ? Object.fromEntries(j.own.gives.map((g, i) => [g.name, jobLeaves(l.gives[i]) ? 'leaves it' : rnd(l.gives[i])])) : null, problem: jobState(j.id).says || undefined }; }),
        values: Object.fromEntries(jobValues(P).map(v => [v.id, [v.about, v.n > 1 ? `${v.n} numbers` : '', v.unit].filter(Boolean).join(', ')])), controls: P.knobs.filter(jobMaySet).map(k => `${k.name}: ${k.label} (${rtFmt(k.min ?? 0)} to ${rtFmt(k.max ?? 1)})`), library: jobLibrary().map(j => `${j.name}: ${j.label}. ${j.about}`),
        places: [...computers().boards.map(b => `${b.id}: ${b.name}`), 'ground'] };
    } },
  set_job: { desc: 'Make one of the person\'s own jobs, change one (by its name), or take one from the library (from_library). Only the fields given change. code: `function NAME(st, s, knobs, dt) { … return { give: number, … }; }`, in the flight code\'s JavaScript: st is its own memory, s.GROUP the values it takes (null while not heard: check it), knobs.PARAM its parameters; return LEAVE for a value whose control should stay as the person has it. takes: ids from get_jobs values. gives: [{name, label, unit, to: a control it sets}]. params: [{name, label, min, max, value, unit}]. hz: runs a second (at most 100). react: must act within [s]. runs_on / stand_in: a board id or ground (stand_in null: none). It steers for real when the drone is connected: say what it will do.',
    params: obj({ name: { type: 'string' }, from_library: { type: 'string' }, label: { type: 'string' }, about: { type: 'string' }, takes: { type: 'array', items: { type: 'string' } }, gives: { type: 'array', items: { type: 'object' } }, params: { type: 'array', items: { type: 'object' } }, code: { type: 'string' }, hz: { type: 'number' }, react: { type: 'number' }, least: { type: 'number' }, on: { type: 'boolean' }, runs_on: { type: ['integer', 'string'] }, stand_in: { type: ['integer', 'string', 'null'] } }),
    run: a => {
      let id = a.name ? JOB_PRE + a.name : null; const known = id && jobOf(id), fail = e => { if (e) throw new Error(e); };
      if (a.from_library) { const L = jobLibrary().find(j => j.name === a.from_library); if (!L) throw new Error('not in the library: see get_jobs'); const { mine, ...x } = L, r = jobAdd(x); fail(r.error); id = r.id; }
      const set = ['label', 'about', 'takes', 'gives', 'params', 'hz', 'react', 'least'].filter(k => a[k] !== undefined);
      if (set.length || a.code !== undefined || a.on !== undefined) fail(jobsEdit((jobs, files) => {
        let j = jobs.find(j => JOB_PRE + j.name === id); if (!j) { if (!a.label) throw new Error('a new job needs a label'); j = { name: a.name || jobName(a.label, jobNameTaken(files, jobs)), hz: 10, takes: [], gives: [], params: [] }; id = JOB_PRE + j.name; jobs.push(j); }
        for (const k of set) j[k] = a[k]; if (a.on === false) j.on = false; else if (a.on) delete j.on;
        if (a.code !== undefined) { const n = /^\s*function\s+([A-Za-z_$][\w$]*)\s*\(/.exec(a.code)?.[1]; if (!n || n === 'tick' || n === 'pi') throw new Error('code is one function with a name of its own'); if (j.fn && j.fn !== n && !jobs.some(x => x !== j && x.fn === j.fn)) delete files[j.fn]; files[n] = a.code; j.fn = n; delete j.program; }
      }, known ? 'a job changed' : 'a new job'));
      if (!id || !jobOf(id)) throw new Error('no such job: see get_jobs'); const to = v => v === 'ground' ? v : +v;
      if (a.runs_on !== undefined) fail(jobPlace(id, to(a.runs_on))); if (a.stand_in !== undefined) fail(jobStandInSet(id, a.stand_in === null ? null : to(a.stand_in)));
      return { job: id.slice(JOB_PRE.length), runs_on: spotName(jobAt(id)), problem: jobState(id).says || null };
    } },
  remove_job: { desc: 'Remove one of the person\'s own jobs from the design, with its function (they can undo it).', params: obj({ name: { type: 'string' } }, ['name']),
    run: a => { if (!jobOf(JOB_PRE + a.name)) throw new Error('no such job'); const e = jobDelete(JOB_PRE + a.name); if (e) throw new Error(e); return { removed: a.name }; } },
  run_js: { desc: 'Run JavaScript in the page, for anything the other tools don\'t reach (only when Settings allow it). The code is a function body; return a value (kept short). All of the simulator\'s globals are in scope (cfg, S, brt…).',
    params: obj({ code: { type: 'string' } }, ['code']),
    run: async (a, item) => {
      if (!agent.cfg.allowJs) throw new Error('the person hasn\'t allowed running JavaScript (AI tab, Settings)');
      if (agent.cfg.askJs && !(await agentConfirm(item, 'Run this JavaScript in the page?'))) return { error: 'the person declined to run it' };
      let out = await (new Function('"use strict";\nreturn (async () => {\n' + a.code + '\n})();'))();
      try { out = JSON.parse(JSON.stringify(out ?? null, (k, v) => (typeof v === 'number' && !isFinite(v) ? String(v) : v))); } catch (e) { out = String(out); }
      return { result: out };
    } },
});
