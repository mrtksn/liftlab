'use strict';
// The person's own flight programs (the FC lab's Save and Load): whole projects by name, kept in this browser for every
// drone, in IndexedDB (a program is some 200 KB, and localStorage holds 5 MB of everything). { id, name, saved (ms),
// project }. Under a name that is there already, it takes its place.
const PROGRAM_SHELF = {
  db: null,
  open() {
    return this.db ||= new Promise((ok, no) => {
      const r = indexedDB.open('liftlab-programs', 1);
      r.onupgradeneeded = () => r.result.createObjectStore('programs', { keyPath: 'id' });
      r.onsuccess = () => ok(r.result); r.onerror = () => no(r.error);
    }).catch(e => { this.db = null; throw e; });
  },
  async run(mode, fn) {
    const db = await this.open();
    return new Promise((ok, no) => {
      const t = db.transaction('programs', mode), r = fn(t.objectStore('programs'));
      t.oncomplete = () => ok(r && r.result); t.onerror = t.onabort = () => no(t.error || new Error('this browser didn\'t keep it'));
    });
  },
  // The newest first
  async list() { return (await this.run('readonly', s => s.getAll())).sort((a, b) => b.saved - a.saved); },
  async put(name, project) {
    const was = (await this.list()).find(p => p.name.toLowerCase() === name.toLowerCase());
    const p = { id: was ? was.id : 'own-' + crypto.getRandomValues(new Uint32Array(2)).join('-'), name, saved: Date.now(), project: JSON.parse(JSON.stringify(project)) };
    await this.run('readwrite', s => s.put(p)); return p;
  },
  drop(id) { return this.run('readwrite', s => s.delete(id)); },
};
