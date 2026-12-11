'use strict';
// The freeze recorder: when the page stops answering for two seconds or more, it notes when, for how long and, where
// that can be told, why, and says so in the Console. A worker asks the page "there?" twice a second and keeps the
// notes (IndexedDB), so a freeze that ends in the tab being closed is still there after the reload.
//   Why: Chrome's long animation frames name the script that held the page. The worker's own clock tells a busy page
//   from a busy computer: if the worker ran late too, it wasn't the page's code.
// A page can also seem frozen while its code runs: the screen no longer redrawn, or clicks not reaching it, or reaching
// something unseen. So every five seconds it also notes the pulse: frames drawn, clicks and keys that arrived, where
// the last click landed, any dialog open. The last ten minutes are kept.
// In the Console's command line, liftlabFreezes() gives all the notes, liftlabPulse() the pulses.
(() => {
  if (window.parent !== window || !window.Worker || !window.indexedDB) return;   // (the FC lab inside shares this page's thread)

  function recorder() {
    const STEP = 500, FROZEN = 2000, GONE = 5000, KEEP = 30, PULSES = 120, PAGES = 5;
    const me = Date.now() + '-' + Math.random().toString(36).slice(2, 7);
    let asked = 0, waiting = false, late = 0, tick = Date.now(), now = null, context = null, n = 0, paused = false;
    const pulse = { id: 'pulse-' + me, kind: 'pulse', at: Date.now(), beats: [] };
    const db = new Promise((ok, no) => {
      const r = indexedDB.open('liftlab-freezes', 1);
      r.onupgradeneeded = () => r.result.createObjectStore('notes', { keyPath: 'id' });
      r.onsuccess = () => ok(r.result); r.onerror = () => no(r.error);
    });
    const store = mode => db.then(d => d.transaction('notes', mode).objectStore('notes'));
    const all = () => store('readonly').then(s => new Promise(ok => { const r = s.getAll(); r.onsuccess = () => ok(r.result.sort((a, b) => a.at - b.at)); }));
    const save = note => store('readwrite').then(s => { s.put(note); }).catch(() => {});
    const fresh = (at, more) => ({ id: me + '-' + ++n, at, seen: Date.now(), ms: 0, ...more });
    // how late this worker's own clock is running
    const behind = () => Math.max(0, Date.now() - tick - STEP - 250);
    setInterval(() => {
      if (paused) return;
      late += waiting ? behind() : 0; tick = Date.now();
      if (!waiting) { waiting = true; asked = tick; late = 0; postMessage({ ask: true }); return; }
      if (tick - asked < FROZEN) return;
      if (!now) now = fresh(asked, { kind: 'frozen', context });
      now.ms = tick - asked; now.late = late; now.seen = tick; save(now);
    }, STEP);
    onmessage = e => {
      const m = e.data;
      if ('dialog' in m) {
        paused = m.dialog; waiting = false; now = null; tick = Date.now();
      } else if (m.here) {
        context = m.context;
        if (m.beat) { pulse.beats.push(m.beat); if (pulse.beats.length > PULSES) pulse.beats.shift(); pulse.seen = Date.now(); save(pulse); }
        const ms = Date.now() - asked, wait = late + behind();
        if (waiting && (now || ms >= FROZEN)) {
          const note = now || fresh(asked, { kind: 'frozen', context });
          note.ms = ms; note.late = wait; note.seen = Date.now(); note.over = true;
          save(note); postMessage({ over: note });
        }
        waiting = false; now = null; tick = Date.now();
      } else if (m.note) {
        save(m.note.id ? m.note : fresh(m.note.at, { ...m.note, over: true }));
      } else if (m.list) {
        all().then(everything => {
          const drop = old => store('readwrite').then(s => { old.forEach(x => s.delete(x.id)); });
          const pulses = everything.filter(x => x.kind === 'pulse'), notes = everything.filter(x => x.kind !== 'pulse');
          drop(pulses.splice(0, Math.max(0, pulses.length - PAGES)));
          // a freeze nothing ended, and that no worker is still adding to: that page was closed while frozen
          const cut = Date.now() - GONE;
          for (const note of notes) if (note.kind === 'frozen' && !note.over && !note.closed && note.seen < cut) { note.closed = true; save(note); }
          drop(notes.splice(0, Math.max(0, notes.length - KEEP)));
          postMessage({ list: m.pulses ? pulses : notes, key: m.list });
        }).catch(() => postMessage({ list: [], key: m.list }));
      }
    };
  }

  let worker;
  try { worker = new Worker(URL.createObjectURL(new Blob([`(${recorder})()`], { type: 'text/javascript' }))); }
  catch (e) { return; }

  // What the page was doing, sent with every answer: after a freeze, the last one is from just before it
  const context = () => {
    const c = { hidden: document.hidden };
    if (typeof TELEMETRY !== 'undefined') c.source = TELEMETRY.source?.label;
    if (performance.memory) c.memoryMB = Math.round(performance.memory.usedJSHeapSize / 1e6);
    return c;
  };

  // A dialog of the browser's own (confirm, alert, prompt) stops the page too, and isn't a freeze
  for (const name of ['alert', 'confirm', 'prompt']) {
    const native = window[name].bind(window);
    window[name] = (...args) => {
      worker.postMessage({ dialog: true });
      try { return native(...args); } finally { worker.postMessage({ dialog: false }); }
    };
  }

  // The frames that took long, and the scripts in them (Chrome)
  const frames = [];
  let lastFrozen = -Infinity;
  const observe = (type, more, each) => {
    if (!window.PerformanceObserver?.supportedEntryTypes?.includes(type)) return;
    new PerformanceObserver(list => list.getEntries().forEach(each)).observe({ type, ...more });
  };
  observe('long-animation-frame', { buffered: true }, f => {
    if (f.duration < 200) return;
    frames.push({
      from: f.startTime, to: f.startTime + f.duration,
      scripts: f.scripts.map(s => ({
        ms: Math.round(s.duration), fn: s.sourceFunctionName || s.invoker || '(unnamed)',
        file: (s.sourceURL || '').split('/').pop().split('?')[0], at: s.sourceCharPosition, called: s.invoker,
      })),
    });
    if (frames.length > 40) frames.shift();
  });
  // A click or key that waited long while the page was otherwise answering: the delay is outside the page's code
  observe('event', { durationThreshold: 1000 }, e => {
    const ms = e.processingStart - e.startTime;
    if (ms < 5000 || e.startTime - lastFrozen < 0) return;
    const note = { kind: 'input', at: Math.round(Date.now() - (performance.now() - e.startTime)), ms: Math.round(ms), event: e.name, context: context() };
    tell(note);
  });

  // The screen: a frame should come many times a second while the page is in view
  let frames5 = 0, frameAt = performance.now(), stalled = 0;
  const frame = () => {
    const t = performance.now();
    if (stalled) { tell({ kind: 'screen', at: Math.round(Date.now() - (t - stalled)), ms: Math.round(t - stalled), context: context() }); stalled = 0; }
    frameAt = t; frames5++; requestAnimationFrame(frame);
  };
  requestAnimationFrame(frame);
  document.addEventListener('visibilitychange', () => { frameAt = performance.now(); stalled = 0; });
  // What reaches the page from the mouse and keyboard
  const got = { clicks: 0, keys: 0, moves: 0, on: undefined };
  const named = el => el?.tagName ? el.tagName.toLowerCase() + (el.id ? '#' + el.id : typeof el.className === 'string' && el.className ? '.' + el.className.trim().split(/\s+/)[0] : '') : undefined;
  const hear = (type, each) => addEventListener(type, each, { capture: true, passive: true });
  hear('pointerdown', e => { got.clicks++; got.on = named(e.target); });
  hear('keydown', () => { got.keys++; });
  hear('pointermove', () => { got.moves++; });
  hear('webglcontextlost', () => tell({ kind: 'graphics', at: Date.now(), ms: 0, context: context() }));
  let beatAt = performance.now();
  function beat() {
    const t = performance.now(), over = t - beatAt;
    if (over < 5000) return undefined;
    const b = {
      at: Date.now(), fps: Math.round(frames5 * 1000 / over), ...got, ...context(),
      dialogs: [...document.querySelectorAll('dialog[open]')].map(named),
      build: document.querySelector('[data-liftlab-build]')?.textContent,
    };
    beatAt = t; frames5 = 0; Object.assign(got, { clicks: 0, keys: 0, moves: 0 });
    return b;
  }

  const seconds = ms => (ms / 1000).toFixed(ms < 10000 ? 1 : 0) + ' s';
  function why(note) {
    if (note.closed) return 'The tab was closed or reloaded before it recovered, so the browser couldn’t say which code it was in.';
    if (note.late > note.ms * 0.3) return 'The computer was too busy or asleep: the recorder’s own clock stopped too.';
    const top = note.scripts?.[0];
    if (top && top.ms > note.ms * 0.3) return `LiftLab’s code held the page: ${top.fn}${top.file ? ' in ' + top.file : ''}, for ${seconds(top.ms)}.`;
    return 'The browser names no code that held the page.';
  }
  function say(note) {
    const when = new Date(note.at).toLocaleString();
    const text = note.kind === 'input' ? `A ${note.event} waited ${seconds(note.ms)} at ${when}, with the page itself still running.`
      : note.kind === 'screen' ? `The screen wasn’t redrawn for ${seconds(note.ms)} at ${when}, with the page’s code still running.`
      : note.kind === 'graphics' ? `The browser took the 3D view’s graphics away at ${when}.`
      : `The page froze for ${note.closed ? 'at least ' : ''}${seconds(note.ms)} at ${when}. ${why(note)}`;
    window.liftlabConsole?.write('warning', 'Freeze recorder', text, { detail: JSON.stringify(note, null, 1) });
  }

  const asks = new Map();
  let key = 0;
  const list = pulses => new Promise(ok => { asks.set(++key, ok); worker.postMessage({ list: key, pulses }); });
  window.liftlabFreezes = () => list(false);
  window.liftlabPulse = () => list(true);
  function tell(note) { say(note); worker.postMessage({ note }); }

  worker.onmessage = e => {
    const m = e.data;
    if (m.ask) {
      if (!document.hidden && !stalled && performance.now() - frameAt > 5000) stalled = frameAt;
      worker.postMessage({ here: true, context: context(), beat: beat() });
    }
    else if (m.list) { asks.get(m.key)?.(m.list); asks.delete(m.key); }
    else if (m.over) {
      const note = m.over, to = performance.now(), from = to - note.ms - 1000;
      lastFrozen = to;
      // (the long frame is reported once it's over, a moment after the page answers again)
      setTimeout(() => {
        const byScript = new Map();
        for (const f of frames) if (f.to > from && f.from < to + 500) for (const s of f.scripts) {
          const k = s.fn + ' ' + s.file, o = byScript.get(k);
          if (o) o.ms += s.ms; else byScript.set(k, { ...s });
        }
        note.scripts = [...byScript.values()].sort((a, b) => b.ms - a.ms).slice(0, 5);
        tell(note);
      }, 500);
    }
  };

  // The earlier ones, a while after the start (a freeze that closed the tab is one of them)
  setTimeout(() => list(false).then(notes => notes.slice(-5).forEach(say)), 6000);
})();
