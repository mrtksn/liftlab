'use strict';
// The agent's tools for the design's program (docs/fc-runtime.md): what the flight controller runs, in the simulator
// as on the drone's ESP32. It reads the project, what each function can use (rt-program.js rtContext, as the FC lab's
// reference shows it), changes files (all at once, only when the whole project still compiles), and runs it in the
// simulator: Run, Stop, its knobs, what it shows and logs.
// While the person has the FC lab open, the changes go into the lab's editor, on top of what they haven't saved, and
// show there; save_program makes them the design's. Otherwise they go straight into the design (Undo in the chat).
// It never drives the real drone: with one connected, the run tools say so and do nothing.

const agentLab = () => (typeof labOpen === 'function' && labOpen() && LAB.frame && LAB.frame.contentWindow && LAB.frame.contentWindow.fcIde) || null;
// The project the person works on: the lab's (with its unsaved edits), else the design's
function agentProject() {
  const L = agentLab();
  if (L) { const p = L.P0(); return { where: 'fc_lab', project: { files: { ...p.files }, panel: p.panel, constants: p.constants } }; }
  const sw = softwareOf();
  return { where: 'design', project: sw ? { files: { ...sw.project.files }, panel: sw.project.panel, constants: sw.project.constants } : null };
}
// What a project costs the ESP32 (and the Pi), or why it doesn't compile
function agentBuild(project) {
  // (the compiler reads only what tick and pi reach: a function nothing calls yet must still parse, and be the one it's named)
  const unread = [];
  for (const [k, src] of Object.entries(project.files)) {
    if (k === 'tick' || k === 'pi') continue;
    try { const ast = rnParse(src); if (ast.type !== 'Function' || ast.name !== k) unread.push({ file: k, line: null, reason: `its file holds function ${k}(…) { … }, and only that` }); }
    catch (e) { unread.push({ file: k, line: e.pos != null ? src.slice(0, e.pos).split('\n').length : null, reason: e.message.replace(/ \(line \d+(, column \d+)?\)$/, '') }); }
  }
  if (unread.length) return { compiles: false, errors: unread };
  const C = rtCompile(project);
  if (C.errors && C.errors.length) return { compiles: false, errors: C.errors.map(e => ({ file: e.file, line: e.line, reason: e.reason })) };
  const im = rtImage(C), P = C.P, out = { compiles: true,
    esp32: { image_bytes: im.bytes, image_max: RT_IMG_MAX, code_words: P.code.length, code_max: RT_CODE_MAX, memory_floats: P.arenaSize, memory_max: RT_ARENA_MAX, tick_steps_max: P.fns.tick.maxSteps, too_big: im.tooBig || undefined } };
  if (C.pi) { const pm = rtPiImage(C); out.pi = { image_bytes: pm.bytes, image_max: RT_PI_IMG_MAX, code_words: C.pi.P.code.length, memory_floats: C.pi.P.arenaSize, hz: C.panel.pi.hz }; }
  return out;
}
const agentFileKey = f => f === '#panel' ? 'panel' : f === '#constants' ? 'constants' : f;
function agentRunView() {
  const R = brt.rt; if (!R) return { running: false, why: runtimeOn() ? (brt.err || 'not started') : 'the design has no program: LiftLab\'s flight core flies it' };
  const st = runtimeState() || ['–', ''], f = R.tel, panel = R.C.panel;
  const out = { state: st[0], why: st[1], time_s: r2(R.t), knobs: Object.fromEntries(panel.knobs.map(k => [k.name, k.kind === 'button' ? 'button' : r2(+(R.knobs[k.name] ?? k.value))])) };
  if (f) {
    const nOut = f[9] | 0, nShow = f[10] | 0, base = 11 + 21;
    out.outputs = Array.from(f).slice(base, base + nOut).map(v => r2(v));
    out.show = Object.fromEntries(panel.show.map((n, i) => [n, i < nShow ? +(+f[base + nOut + i]).toFixed(4) : null]));
  }
  if (R.pi) { const ps = runtimePiState(); out.pi = { state: ps && ps[0], why: ps && ps[1], show: Object.fromEntries(panel.pi.show.map((n, i) => [n, R.pi.show[i] ?? null])) }; }
  out.log = R.logs.slice(-12).map(l => `#${l.step} ${l.file}: ${l.text}`);
  return out;
}

Object.assign(AGENT_TOOLS, {
  get_program: { desc: 'The design\'s program (what the flight controller runs, in the simulator and on the drone\'s ESP32): where edits go (fc_lab: the person\'s open FC lab editor, with what they haven\'t saved; design: the design itself), its functions (parameters, first comment, callers), the panel (knobs, show), the constants, whether it compiles (errors with file and line) and what it takes of the ESP32. With `file` (tick, pi, a function, panel or constants): that file\'s source.',
    params: obj({ file: { type: 'string' } }),
    run: a => {
      const { where, project } = agentProject();
      if (!project) return { where, none: true, note: 'The design has no program: LiftLab\'s flight core flies it. edit_program starts one from the design\'s starter (the sticks to the motors through a mixer; nothing holds it level).' };
      if (a.file) {
        const k = agentFileKey(a.file), src = k === 'panel' ? project.panel : k === 'constants' ? project.constants : project.files[k];
        if (src == null) throw Error(`no file ${a.file}: ${Object.keys(project.files).join(', ')}, panel, constants`);
        return { where, file: k, lines: src.split('\n').length, code: src };
      }
      const files = project.files, L = agentLab();
      let panel = null; try { panel = rtPanel(project.panel); } catch (e) {}
      return { where, ...(L ? { lab: L.status() } : {}),
        functions: Object.keys(files).map(k => ({ name: k, params: rtFnSig(k, files[k]), about: rtFnAbout(files[k]) || undefined, lines: files[k].split('\n').length,
          called_by: k === 'tick' ? 'the runtime, every loop' : k === 'pi' ? 'the Pi\'s runtime' : Object.keys(files).filter(x => x !== k && rtCallsIn(files[x], [k]).length) })),
        panel: panel ? { knobs: panel.knobs.map(k => ({ name: k.name, kind: k.kind, label: k.label !== k.name ? k.label : undefined, ...(k.kind === 'slider' || k.kind === 'pi' ? { min: k.min, max: k.max, start: k.value } : {}), stick: k.stick, test: k.test, keep: k.keep, from: k.from })), show: panel.show, pi: project.files.pi != null ? panel.pi : undefined, attitude: panel.attitude } : 'the panel doesn\'t parse',
        constants: (() => { try { return Object.keys(JSON.parse(project.constants || '{}')); } catch (e) { return 'the constants don\'t parse: ' + e.message; } })(),
        build: agentBuild(project) };
    } },
  get_program_context: { desc: 'What one function of the program can use, as the FC lab\'s reference shows it: for tick and pi their inputs (every field of s with its unit, knobs by name, st, dt) and what they return (out, show names, panic); for other functions their parameters and callers; then the constants with values, the other functions and the built-ins (vector, matrix, quaternion helpers, clamp, log, trace, Math, G/D2R/R2D, lists). Read it before writing a function.',
    params: obj({ file: { type: 'string' } }, ['file']),
    run: a => {
      const { project } = agentProject(); if (!project) throw Error('the design has no program yet (edit_program starts one)');
      return Object.fromEntries(rtContext(project, a.file).map(([t, rows]) => [t, rows.map(([c, d]) => c ? `${c}: ${d}` : d)]));
    } },
  edit_program: { desc: 'Change the program: `files` maps a file to its whole new source (tick, pi, a function: exactly one function in it, named as the file; panel and constants: their JSON text); `remove` lists functions to delete. All of it at once, and only if the whole project still compiles: otherwise nothing changes and the errors come back. In the FC lab the changes go into the person\'s editor (save_program makes them the design\'s); else into the design, and the simulator restarts on the ground with it.',
    params: obj({ files: { type: 'object', additionalProperties: { type: 'string' } }, remove: { type: 'array', items: { type: 'string' } } }),
    run: async (a, item) => {
      const files = a.files || {}, remove = a.remove || [];
      if (!Object.keys(files).length && !remove.length) throw Error('nothing to change: give files or remove');
      let { where, project } = agentProject();
      if (!project) { const st = designStarter(); if (!st) throw Error('the design has no motor wired to its flight controller: nothing for a program to drive'); project = { ...st.project, files: { ...st.project.files } }; }
      const next = { files: { ...project.files }, panel: project.panel, constants: project.constants };
      for (const [f, src] of Object.entries(files)) {
        const k = agentFileKey(f);
        if (typeof src !== 'string') throw Error(`${f}: its source as text`);
        if (k === 'panel') next.panel = src; else if (k === 'constants') next.constants = src;
        else { if (!/^[A-Za-z_$][\w$]*$/.test(k)) throw Error(`${f} isn't a plain name`); if (!rtFnSig(k, src)) throw Error(`${f}: its file holds function ${k}(…) { … }, and only that`); next.files[k] = src; }
      }
      for (const k of remove) { if (k === 'tick') throw Error('tick stays: the runtime calls it'); delete next.files[k]; }
      const b = agentBuild(next);
      if (!b.compiles) return { applied: false, where, ...b, note: 'nothing changed' };
      if (b.esp32.too_big) return { applied: false, where, ...b, note: 'it compiles, but the image is too big for the ESP32: nothing changed' };
      if (agent.cfg.askFormulas && !(await agentConfirm(item, `Apply this change to the program (${[...Object.keys(files), ...remove.map(r => 'remove ' + r)].join(', ')})?`))) return { error: 'the person declined this change' };
      const L = agentLab();
      if (L && where === 'fc_lab') {
        const before = L.P0(), prev = { files: { ...before.files }, panel: before.panel, constants: before.constants };
        const fmap = Object.fromEntries(Object.entries(files).map(([f, s]) => [agentFileKey(f), s]));
        const problems = L.agentEdit(fmap, remove);
        item.undo = { label: 'Undo this program change', run: () => { const cur = L.P0(); L.agentEdit({ ...prev.files, panel: prev.panel, constants: prev.constants }, Object.keys(cur.files).filter(k => prev.files[k] == null)); return 'the FC lab\'s editor: back to the program before this change'; } };
        return { applied: true, where, ...b, lab_problems: problems.length ? problems : undefined, note: 'in the FC lab\'s editor, not saved: save_program makes it the design\'s (the simulator then flies it)' };
      }
      const prev = softwareOf() ? { ...softwareOf().project } : null;
      setSoftware(next, 'software'); if (typeof renderSoftwareTab === 'function') renderSoftwareTab(true);
      item.undo = { label: 'Undo this program change', run: () => { setSoftware(prev, 'software'); if (typeof renderSoftwareTab === 'function') renderSoftwareTab(true); return prev ? 'the design\'s program is back as it was' : 'the design has no program again'; } };
      return { applied: true, where: 'design', ...b, note: 'the design\'s program now: the simulated drone starts again on the ground with it, Ready (program_run run sends its outputs to the motors)' };
    } },
  save_program: { desc: 'In the FC lab: make the editor\'s program the design\'s (as its Save changes to the design): the simulator flies it, starting again on the ground. Only when it compiles.',
    params: obj({}),
    run: () => {
      const L = agentLab(); if (!L) return { saved: false, note: 'the FC lab isn\'t open: edit_program already changes the design itself' };
      if (!L.saveDesign()) return { saved: false, errors: L.status().problems };
      return { saved: true, note: 'the design\'s program now; the simulated drone is on the ground, Ready' };
    } },
  program_run: { desc: 'The program in the simulator: status (its state, why, the knobs, its outputs, the values it shows, its last log lines, and the Pi\'s program), run (its outputs go to the motors; restarts a program that failed), stop (the motors at their stop pulse), knobs (set sliders and switches by name: {"throttle": 0.4}), press (buttons by name, pressed for one loop). Then wait to let it fly and status again. The simulator only: with the real drone connected, the person drives it.',
    params: obj({ action: { type: 'string', enum: ['status', 'run', 'stop', 'knobs', 'press'] }, knobs: { type: 'object', additionalProperties: { type: 'number' } }, press: { type: 'array', items: { type: 'string' } } }, ['action']),
    run: a => {
      if (typeof droneOn === 'function' && droneOn() && a.action !== 'status') throw Error('the real drone is connected: its program, knobs, Run and Stop are the person\'s');
      if (typeof droneOn === 'function' && droneOn()) return { note: 'the real drone is connected: the simulation is paused; this is the drone\'s state', state: runtimeState() };
      const R = brt.rt;
      if (a.action !== 'status' && !R) throw Error(runtimeOn() ? 'the program isn\'t running in the simulator: ' + (brt.err || 'not started') : 'the design has no program');
      if (a.action === 'run' || a.action === 'stop') runtimeCtl(a.action);
      if (a.action === 'knobs') for (const [n, v] of Object.entries(a.knobs || {})) {
        const k = R.C.panel.knobs.find(x => x.name === n); if (!k) throw Error(`no knob ${n}: ${R.C.panel.knobs.map(x => x.name).join(', ')}`);
        if (k.kind === 'button' || k.kind === 'pi') throw Error(`${n} is a ${k.kind === 'pi' ? 'knob the Pi sets' : 'button: press it'}`);
        runtimeKnob(n, k.kind === 'switch' ? (v ? 1 : 0) : clamp(+v, k.min, k.max));
      }
      if (a.action === 'press') for (const n of a.press || []) { const k = R.C.panel.knobs.find(x => x.name === n && x.kind === 'button'); if (!k) throw Error(`no button ${n}`); runtimeKnob(n, 1); }
      return agentRunView();
    } },
});
// The chat's line for each (agent-ui.js AI_DESC takes these)
const AI_DESC_PROGRAM = {
  get_program: a => a.file ? `Read the program's ${a.file}` : 'Read the program',
  get_program_context: a => `What ${a.file} can use`,
  edit_program: a => `Change the program: ${[...Object.keys(a.files || {}), ...(a.remove || []).map(r => '−' + r)].join(', ')}`,
  save_program: () => 'Save the program to the design',
  program_run: a => a.action === 'knobs' ? `Set ${Object.entries(a.knobs || {}).map(([k, v]) => k + ' ' + v).join(', ')}` : a.action === 'press' ? `Press ${(a.press || []).join(', ')}` : a.action === 'status' ? 'The program\'s state' : a.action === 'run' ? 'Run the program' : 'Stop the program',
};
