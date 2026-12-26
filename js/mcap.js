'use strict';
// An MCAP file, written (https://mcap.dev/spec): the container robot tools share (Foxglove, Lichtblick, PlotJuggler, ROS
// 2's own bags). Its messages are ROS 2's: every topic carries its message's definition, so the file itself says what is
// in it, and the numbers lie in it as they are (CDR), in a fraction of the room text takes. Nothing here knows what is
// logged: js/flight-log.js fills one from a flight, and another log can be filled the same way.
//
//   const Power = rosType('liftlab_msgs/Power', [['float32', 'volts'], ['float32', 'amps']]);
//   const M = mcapWriter(), power = M.topic('/power', Power);
//   M.message(power, ns, [7.4, 3.2]);            // ns: when, a BigInt of nanoseconds since 1970; then its fields, in order
//   M.about('flight', { design: 'Quad' });       // words beside the data
//   const bytes = mcapJoin(await M.end(slice));  // slice: awaited now and then in long work (flSlicer)
//
// Messages lie in chunks of about 1 MB, each with an index by topic, so a reader jumps to a moment without reading the
// rest. They aren't compressed: MCAP takes zstd and lz4, which a browser doesn't have, and a zip around it does as well.

const MC_OP = { HEADER: 1, FOOTER: 2, SCHEMA: 3, TOPIC: 4, MESSAGE: 5, CHUNK: 6, MESSAGE_INDEX: 7, CHUNK_INDEX: 8, STATISTICS: 11, ABOUT: 12, ABOUT_INDEX: 13, SUMMARY_OFFSET: 14, DATA_END: 15 };
const MC_MAGIC = Uint8Array.of(0x89, 0x4D, 0x43, 0x41, 0x50, 0x30, 0x0D, 0x0A), MC_CHUNK = 1 << 20, MC_TEXT = new TextEncoder(), MC_CDR = Uint8Array.of(0, 1, 0, 0);   // (CDR's head: little-endian)
const MC_CRC = Uint32Array.from({ length: 256 }, (_, i) => { for (let k = 0; k < 8; k++) i = i & 1 ? 0xEDB88320 ^ i >>> 1 : i >>> 1; return i >>> 0; });
async function mcCrc(parts, slice = async () => {}) {
  let c = 0xFFFFFFFF;
  for (const b of parts) for (let i = 0; i < b.length;) { const e = Math.min(b.length, i + 262144); for (; i < e; i++) c = MC_CRC[(c ^ b[i]) & 255] ^ c >>> 8; await slice(); }
  return (c ^ 0xFFFFFFFF) >>> 0;
}
function mcapJoin(parts) { const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0)); let at = 0; for (const p of parts) { out.set(p, at); at += p.length; } return out; }

// Bytes one after the other, little-endian, with room made as they come
function mcBytes(room = 256) {
  let b = new Uint8Array(room), v = new DataView(b.buffer), n = 0;
  const take = k => { if (n + k > b.length) { const more = new Uint8Array(Math.max(2 * b.length, n + k)); more.set(b.subarray(0, n)); b = more; v = new DataView(b.buffer); } n += k; return n - k; };
  const B = {
    size: () => n, bytes: () => b.slice(0, n),
    u8(x) { const p = take(1); b[p] = x; return B; }, u16(x) { const p = take(2); v.setUint16(p, x, true); return B; }, u32(x) { const p = take(4); v.setUint32(p, x, true); return B; },
    i32(x) { const p = take(4); v.setInt32(p, x, true); return B; }, f32(x) { const p = take(4); v.setFloat32(p, x, true); return B; },
    u64(x) { const p = take(8); v.setBigUint64(p, BigInt(x), true); return B; },
    raw(x) { const p = take(x.length); b.set(x, p); return B; },
    text(s) { const t = MC_TEXT.encode(s); return B.u32(t.length).raw(t); },
    // A map or a list: its bytes' count, then what `fill` writes
    counted(fill) { const p = take(4); fill(B); v.setUint32(p, n - p - 4, true); return B; },
    // A record: its kind, its length, then what `fill` writes
    record(op, fill) { B.u8(op); const p = take(8); fill(B); v.setBigUint64(p, BigInt(n - p - 8), true); return B; },
  };
  return B;
}

/* ── ROS 2 messages ── */
// A message type. fields: [[type, name], …]: float32, int32, uint32, uint8, string, uint8[] or another rosType; a constant
// has its value in its name ('INFO=20')
const rosType = (name, fields) => ({ name, fields });
const rosLines = T => T.fields.map(([t, name]) => `${t.name || t} ${name}\n`).join('');
function rosDefinition(T) {
  const inside = new Map(), find = x => { for (const [t] of x.fields) if (t.name && !inside.has(t.name)) { inside.set(t.name, t); find(t); } }; find(T);
  return rosLines(T) + [...inside.values()].map(t => `${'='.repeat(80)}\nMSG: ${t.name}\n${rosLines(t)}`).join('');
}
// Names a message's fields can have: small letters, digits and single _, a letter first, each once (Front left → front_left)
function rosNames(names) {
  const had = new Set();
  return names.map(s => {
    const k = String(s).normalize('NFKD').replace(/\p{M}/gu, '').replace(/([a-z\d])([A-Z])/g, '$1_$2').toLowerCase().replace(/[^a-z\d]+/g, '_').replace(/^_+|_+$/g, '').replace(/^(?=\d|$)/, 'n');
    let x = k, n = 2; while (had.has(x)) x = `${k}_${n++}`; had.add(x); return x;
  });
}
// A message's bytes: its fields in order, each number at a multiple of its size from the message's start. A number that
// isn't there is NaN.
function rosPut(B, from, T, values) {
  const align = () => { while ((B.size() - from) & 3) B.u8(0); }; let i = 0;
  for (const [t, name] of T.fields) {
    if (name.includes('=')) continue; const x = values[i++];
    if (t.fields) { rosPut(B, from, t, x); continue; }
    if (t === 'uint8') { B.u8(x); continue; }
    align();
    if (t === 'float32') B.f32(x); else if (t === 'uint32') B.u32(x); else if (t === 'int32') B.i32(x);
    else if (t === 'string') { const s = MC_TEXT.encode(x); B.u32(s.length + 1).raw(s).u8(0); }
    else if (t === 'uint8[]') B.u32(x.length).raw(x);
    else throw new Error('no such type of field: ' + t);
  }
}

/* ── the file ── */
function mcapWriter(library = 'LiftLab') {
  const topics = [], notes = [], chunks = [], words = (B, m) => B.counted(() => { for (const [k, x] of Object.entries(m)) B.text(k).text(String(x)); }); let chunk = null, total = 0;
  // A topic and its message's definition, under one number from 1
  const schemaOf = (B, t) => B.record(MC_OP.SCHEMA, r => r.u16(t.id).text(t.type.name.replace('/', '/msg/')).text('ros2msg').text(rosDefinition(t.type)));
  const topicOf = (B, t) => B.record(MC_OP.TOPIC, r => words(r.u16(t.id).u16(t.id).text(t.topic).text('cdr'), { offered_qos_profiles: '[]' }));
  const close = () => { if (chunk) chunks.push({ ...chunk, B: null, bytes: chunk.B.bytes() }); chunk = null; };
  return {
    topic(topic, type) { const t = { id: topics.length + 1, topic, type, count: 0, said: false }; topics.push(t); return t; },
    message(t, ns, values) {
      if (chunk && chunk.B.size() >= MC_CHUNK) close();
      chunk ||= { B: mcBytes(1 << 16), from: ns, to: ns, index: new Map() };
      if (!t.said) { schemaOf(chunk.B, t); topicOf(chunk.B, t); t.said = true; }   // (before its first message)
      if (ns < chunk.from) chunk.from = ns; if (ns > chunk.to) chunk.to = ns;
      if (!chunk.index.has(t.id)) chunk.index.set(t.id, []);
      chunk.index.get(t.id).push([ns, chunk.B.size()]);
      chunk.B.record(MC_OP.MESSAGE, r => { r.u16(t.id).u32(t.count).u64(ns).u64(ns).raw(MC_CDR); rosPut(r, r.size(), t.type, values); });
      t.count++; total++;
    },
    about(name, words) { notes.push({ name, words }); },
    // → the file, in parts
    async end(slice = async () => {}) {
      close();
      const parts = [], put = b => { parts.push(b); at += b.length; return b.length; }, rec = (op, fill) => mcBytes().record(op, fill).bytes(); let at = 0;
      put(MC_MAGIC); put(rec(MC_OP.HEADER, r => r.text('ros2').text(library)));
      for (const c of chunks) {
        const crc = await mcCrc([c.bytes], slice);
        c.at = at; c.length = put(rec(MC_OP.CHUNK, r => r.u64(c.from).u64(c.to).u64(c.bytes.length).u32(crc).text('').u64(c.bytes.length).raw(c.bytes)));
        c.places = []; c.indexed = 0;
        for (const [id, list] of c.index) { c.places.push([id, at]); c.indexed += put(rec(MC_OP.MESSAGE_INDEX, r => r.u16(id).counted(() => { for (const [ns, p] of list) r.u64(ns).u64(p); }))); }
        await slice();
      }
      for (const n of notes) { n.at = at; n.length = put(rec(MC_OP.ABOUT, r => words(r.text(n.name), n.words))); }
      put(rec(MC_OP.DATA_END, r => r.u32(0)));   // (0: no sum of the whole; each chunk has its own)
      // What a reader looks at first: the topics, how many messages, where the chunks are
      const heard = topics.filter(t => t.said), first = chunks.reduce((a, c) => a == null || c.from < a ? c.from : a, null) ?? 0n, last = chunks.reduce((a, c) => c.to > a ? c.to : a, 0n);
      const groups = [
        [MC_OP.SCHEMA, B => heard.forEach(t => schemaOf(B, t))], [MC_OP.TOPIC, B => heard.forEach(t => topicOf(B, t))],
        [MC_OP.STATISTICS, B => B.record(MC_OP.STATISTICS, r => r.u64(total).u16(heard.length).u32(heard.length).u32(0).u32(notes.length).u32(chunks.length).u64(first).u64(last).counted(() => { for (const t of heard) r.u16(t.id).u64(t.count); }))],
        [MC_OP.CHUNK_INDEX, B => chunks.forEach(c => B.record(MC_OP.CHUNK_INDEX, r => r.u64(c.from).u64(c.to).u64(c.at).u64(c.length).counted(() => { for (const [id, p] of c.places) r.u16(id).u64(p); }).u64(c.indexed).text('').u64(c.bytes.length).u64(c.bytes.length)))],
        [MC_OP.ABOUT_INDEX, B => notes.forEach(n => B.record(MC_OP.ABOUT_INDEX, r => r.u64(n.at).u64(n.length).text(n.name)))]];
      const summary = at, sum = [], offsets = mcBytes();
      for (const [op, fill] of groups) { const B = mcBytes(); fill(B); if (!B.size()) continue; offsets.record(MC_OP.SUMMARY_OFFSET, r => r.u8(op).u64(at).u64(B.size())); const b = B.bytes(); sum.push(b); put(b); }
      const offsetsAt = at, o = offsets.bytes(); sum.push(o); put(o);
      const foot = mcBytes().u8(MC_OP.FOOTER).u64(20).u64(summary).u64(offsetsAt).bytes(); sum.push(foot);
      put(foot); put(mcBytes(4).u32(await mcCrc(sum, slice)).bytes()); put(MC_MAGIC);
      return parts;
    },
  };
}

if (typeof module !== 'undefined') module.exports = { mcapWriter, mcapJoin, mcCrc, rosType, rosNames, rosDefinition };
