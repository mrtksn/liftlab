'use strict';
// Everything LiftLab keeps in this browser (drones, designs, worlds, maps, programs, 3D files, how the panels stand), as
// one bundle: copied to LiftLab's other address, or kept in a file. A browser keeps it by address, so LiftLab at a new
// address starts empty; move.html puts a bundle there. The AI provider's key stays where it was typed.
const MOVE = {
  mine: /^(drone-force-bench|dfb|liftlab|fcide|room-survey)([.\-]|$)/, secret: /^dfb-agent-key$/,
  dbs: ['liftlab-world-objects', 'liftlab-maps', 'liftlab-programs'],
  site: LL_DEFAULTS.site,
  req: r => new Promise((ok, no) => { r.onsuccess = () => ok(r.result); r.onerror = () => no(r.error); r.onblocked = () => no(new Error('LiftLab is open in another tab here')); }),
  done: t => new Promise((ok, no) => { t.oncomplete = () => ok(); t.onerror = t.onabort = () => no(t.error || new Error('this browser didn\'t keep it')); }),
  async dump(name) {   // a database as it is: its stores, their records
    const made = { it: true }, r = indexedDB.open(name); r.onupgradeneeded = e => { if (!e.oldVersion) { made.it = false; r.transaction.abort(); } };
    let db; try { db = await this.req(r); } catch (e) { if (!made.it) return null; throw e; }   // (there was none, and there still is none)
    try {
      const stores = [];
      for (const store of db.objectStoreNames) {
        const s = db.transaction(store).objectStore(store), [keys, values] = await Promise.all([this.req(s.getAllKeys()), this.req(s.getAll())]);
        stores.push({ name: store, keyPath: s.keyPath, autoIncrement: s.autoIncrement, records: values.map((value, i) => s.keyPath ? { value } : { key: keys[i], value }) });
      }
      return { name, version: db.version, stores };
    } finally { db.close(); }
  },
  async gather() {
    const local = {};
    for (let i = 0; i < localStorage.length; i++) { const k = localStorage.key(i); if (this.mine.test(k) && !this.secret.test(k)) local[k] = localStorage.getItem(k); }
    const dbs = []; for (const n of this.dbs) { const d = await this.dump(n); if (d) dbs.push(d); }
    return { liftlab: 'everything', v: 1, from: location.origin, when: Date.now(), local, dbs };
  },
  fits: b => !!b && b.liftlab === 'everything' && b.v === 1 && !!b.local && typeof b.local === 'object' && Object.values(b.local).every(v => typeof v === 'string') && Array.isArray(b.dbs),
  // What a bundle holds, in words
  holds(b) {
    const json = k => { try { return JSON.parse(b.local[k]); } catch (e) { return null; } }, n = v => Array.isArray(v) ? v.length : 0;
    const store = (d, s) => n(b.dbs.find(x => x.name === d)?.stores.find(x => x.name === s)?.records), list = [];
    const add = (k, one, many) => { if (k) list.push(`${k} ${k === 1 ? one : many}`); };
    add(n(json('liftlab-world-v1')?.drones), 'drone in the world', 'drones in the world'); add(n(json('drone-force-bench-v1-designs')), 'saved design', 'saved designs');
    add(store('liftlab-maps', 'maps'), 'map', 'maps'); add(store('liftlab-programs', 'programs'), 'program', 'programs');
    add(store('liftlab-world-objects', 'files') + store('liftlab-world-objects', 'library'), '3D object', '3D objects'); add(n(json('dfb-agent-threads')), 'AI chat', 'AI chats');
    return list;
  },
  // Puts it here, in place of what was. The databases first: if one can't be written, nothing else has changed.
  async put(b) {
    for (const d of b.dbs) {
      if (!this.dbs.includes(d.name)) continue;
      const r = indexedDB.open(d.name, d.version);
      r.onupgradeneeded = () => { for (const s of d.stores) if (!r.result.objectStoreNames.contains(s.name)) r.result.createObjectStore(s.name, { ...(s.keyPath != null ? { keyPath: s.keyPath } : {}), autoIncrement: !!s.autoIncrement }); };
      const db = await this.req(r);
      try {
        const stores = d.stores.filter(s => db.objectStoreNames.contains(s.name)); if (!stores.length) continue;
        const t = db.transaction(stores.map(s => s.name), 'readwrite'), end = this.done(t);
        for (const s of stores) { const at = t.objectStore(s.name); at.clear(); for (const r of s.records) s.keyPath != null ? at.put(r.value) : at.put(r.value, r.key); }
        await end;
      } finally { db.close(); }
    }
    const was = {}; for (const k of Object.keys(localStorage)) if (this.mine.test(k) && !this.secret.test(k)) was[k] = localStorage.getItem(k);
    const write = all => { for (const k of Object.keys(localStorage)) if (this.mine.test(k) && !this.secret.test(k)) localStorage.removeItem(k); for (const [k, v] of Object.entries(all)) if (this.mine.test(k) && !this.secret.test(k)) localStorage.setItem(k, v); };
    try { write(b.local); } catch (e) { write(was); throw new Error('This browser has no room for it'); }
  },
  // A file: JSON, its bytes (3D files, sounds) in base64
  async pack(v) {
    const b64 = async blob => new Promise(ok => { const r = new FileReader(); r.onload = () => ok(String(r.result).split(',')[1] || ''); r.readAsDataURL(blob); });
    if (v instanceof Blob) return { $blob: await b64(v), type: v.type, name: v.name };
    if (v instanceof ArrayBuffer) return { $buffer: await b64(new Blob([v])) };
    if (ArrayBuffer.isView(v)) return { $view: v.constructor.name, data: await b64(new Blob([v])) };
    if (Array.isArray(v)) return Promise.all(v.map(x => this.pack(x)));
    if (v && typeof v === 'object') { const o = {}; for (const [k, x] of Object.entries(v)) if (x !== undefined) o[k] = await this.pack(x); return o; }
    return v;
  },
  unpack(v) {
    const bytes = s => Uint8Array.from(atob(s), c => c.charCodeAt(0));
    if (Array.isArray(v)) return v.map(x => this.unpack(x));
    if (!v || typeof v !== 'object') return v;
    if ('$blob' in v) return v.name ? new File([bytes(v.$blob)], v.name, { type: v.type }) : new Blob([bytes(v.$blob)], { type: v.type });
    if ('$buffer' in v) return bytes(v.$buffer).buffer;
    if ('$view' in v) { const T = { Uint8Array, Int8Array, Uint16Array, Int16Array, Uint32Array, Int32Array, Float32Array, Float64Array }[v.$view] || Uint8Array; return new T(bytes(v.data).buffer); }
    return Object.fromEntries(Object.entries(v).map(([k, x]) => [k, this.unpack(x)]));
  },
  async toFile() {
    const b = await this.pack(await this.gather()), a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([JSON.stringify(b)], { type: 'application/json' }));
    a.download = `liftlab-everything-${new Date().toISOString().slice(0, 10)}.json`; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 10000);
  },
  // Opens LiftLab's other address and hands it the bundle once it asks. Only that address gets it.
  send(to, say) {
    const at = new URL(to.replace(/\/*$/, '/') + 'move.html'), win = window.open(at.href, '_blank');
    if (!win) { say('The browser blocked the new tab. Allow it, then press again.'); return; }
    const hear = async e => {
      if (e.source !== win || e.origin !== at.origin || e.data !== 'liftlab: ready') return;
      removeEventListener('message', hear);
      try { win.postMessage(await this.gather(), at.origin); say('Continue in the new tab.'); } catch (err) { say(`It could not be read: ${err.message}`); }
    };
    addEventListener('message', hear);
  },
  // Is LiftLab open in another tab here? (It would write over what's put here.)
  openElsewhere: () => new Promise(ok => { if (typeof BroadcastChannel === 'undefined') { ok(false); return; } const c = new BroadcastChannel('liftlab-open'); c.onmessage = e => { if (e.data === 'here') { c.close(); ok(true); } }; c.postMessage('who'); setTimeout(() => { c.close(); ok(false); }, 2000); }),
};
if (document.getElementById('designFilesDlg')) {   // LiftLab itself: Import / export
  if (typeof BroadcastChannel !== 'undefined') { const c = new BroadcastChannel('liftlab-open'); c.onmessage = e => { if (e.data === 'who') c.postMessage('here'); }; }
  const $m = id => document.getElementById(id), say = t => { const n = $m('moveNote'); n.textContent = t; n.hidden = !t; }, base = location.href.split(/[?#]/)[0].replace(/[^/]*$/, '');
  const old = (MOVE.site.oldUrls || []).some(u => base === u.replace(/\/*$/, '/'));
  $m('moveTo').hidden = !old; $m('moveTo').textContent = `Copy to ${MOVE.site.url.replace(/^https?:\/\//, '')}`;
  $m('moveTo').onclick = () => { save(); MOVE.send(MOVE.site.url, say); };
  $m('moveFile').onclick = () => { save(); MOVE.toFile().catch(e => say(`It could not be saved: ${e.message}`)); };
}
