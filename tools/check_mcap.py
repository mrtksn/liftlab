#!/usr/bin/env python3
"""Reads an MCAP file (js/mcap.js writes one) by its specification, https://mcap.dev/spec, and checks all of it: every
record, sum, index, offset and count, and each ROS 2 message (CDR) by the definition its topic carries. Prints what is in
it as JSON (a number that isn't there: null).
  python3 tools/check_mcap.py FILE [TOPIC]     with a topic: its messages, one a line, as [seconds, message]"""
import json, re, struct, sys, zlib

MAGIC = b'\x89MCAP0\r\n'
HEADER, FOOTER, SCHEMA, CHANNEL, MESSAGE, CHUNK, MESSAGE_INDEX, CHUNK_INDEX, STATISTICS, METADATA, METADATA_INDEX, SUMMARY_OFFSET, DATA_END = 1, 2, 3, 4, 5, 6, 7, 8, 11, 12, 13, 14, 15


class Bytes:
    def __init__(self, b): self.b, self.at = b, 0
    def take(self, n):
        assert self.at + n <= len(self.b), 'a record ends too early'
        self.at += n; return self.b[self.at - n:self.at]
    def num(self, f): return struct.unpack('<' + f, self.take(struct.calcsize('<' + f)))[0]
    def text(self): return self.take(self.num('I')).decode('utf-8')
    def pairs(self, k, v):
        part = Bytes(self.take(self.num('I'))); out = []
        while part.at < len(part.b): out.append(tuple(part.text() if f == 's' else part.num(f) for f in (k, v)))
        return out
    def done(self): assert self.at == len(self.b), 'a record is longer than what is in it'


def records(b, start, end):
    """(place, kind, content, length with its head) of each record from start to end"""
    at = start
    while at < end:
        assert at + 9 <= end, 'half a record'
        op, n = struct.unpack_from('<BQ', b, at); assert at + 9 + n <= end, f'record {op} at {at} runs past the end'
        yield at, op, b[at + 9:at + 9 + n], 9 + n
        at += 9 + n


PLAIN = dict(float32='f', float64='d', int32='i', uint32='I', uint8='B', byte='B')   # (each on a multiple of its size)


def definition(name, text):
    """A .msg text with those inside it → {type: [(type, is it a list, name)]}, the first under ''"""
    types = {}
    for i, part in enumerate(re.split(r'^={80}\n', text, flags=re.M)):
        lines = part.split('\n'); kind = ''
        if i: assert re.fullmatch(r'MSG: [a-z]\w*/[A-Z]\w*', lines[0]), lines[0]; kind = lines.pop(0)[5:]
        fields = types[kind] = []
        for line in lines:
            line = line.split('#')[0].strip()
            if not line: continue
            t, _, n = line.partition(' ')
            if '=' in n: assert re.fullmatch(r'[A-Z]\w*=\d+', n) and t in PLAIN, line; continue
            assert re.fullmatch(r'(?!.*__)[a-z]([a-z0-9_]*[a-z0-9])?', n) and n not in [f[2] for f in fields], f'{name}: ROS 2 has no such name: {n}'
            fields.append((t.removesuffix('[]'), t.endswith('[]'), n))
        assert fields, f'{name}: ROS 2 has no empty messages'
    for fields in types.values():
        for t, _, n in fields: assert t in PLAIN or t == 'string' or t in types, f'{name}: {n} is of an unknown type, {t}'
    return types


def decode(types, b, where):
    assert b[:4] == b'\0\1\0\0', f'{where}: not little-endian CDR'; r = Bytes(b[4:])
    def one(t):
        if t == 'string':
            n = one('uint32'); s = r.take(n); assert s[-1:] == b'\0' and b'\0' not in s[:-1], where; return s[:-1].decode('utf-8')
        if t not in PLAIN: return whole(t)
        f = PLAIN[t]; gap = -r.at % struct.calcsize(f); assert r.take(gap) == bytes(gap), where
        x = r.num(f); return None if x != x else x
    def whole(t):
        out = {}
        for k, many, n in types[t]: out[n] = ([one(k) for _ in range(one('uint32'))] if k != 'uint8' else r.take(one('uint32')).hex()) if many else one(k)
        return out
    x = whole(''); r.done(); return x


def read(b):
    assert b[:8] == MAGIC and b[-8:] == MAGIC, 'not an MCAP file'
    foot = len(b) - 8 - 29; op, n = struct.unpack_from('<BQ', b, foot); assert (op, n) == (FOOTER, 20), 'no footer'
    summary, offsets, crc = struct.unpack_from('<QQI', b, foot + 9); assert crc == zlib.crc32(b[summary:foot + 25]), "the summary's sum is wrong"
    schemas, channels, raw, heard, messages, chunks, notes, ended, waiting, first = {}, {}, {}, {}, [], [], [], False, None, True

    def inside(op, c):
        r = Bytes(c)
        if op == SCHEMA:
            i, name, enc, data = r.num('H'), r.text(), r.text(), r.text(); r.done(); assert i and enc == 'ros2msg' and re.fullmatch(r'[a-z]\w*/msg/[A-Z]\w*', name); schemas[i] = (name, definition(name, data))
        elif op == CHANNEL:
            i, s, topic, enc, meta = r.num('H'), r.num('H'), r.text(), r.text(), r.pairs('s', 's'); r.done(); assert s in schemas and enc == 'cdr' and [k for k, _ in meta] == ['offered_qos_profiles']; channels[i] = (topic, s)
        else: raise AssertionError(f'record {op} in a chunk')
        assert raw.setdefault((op, i), c) == c

    for at, op, c, size in records(b, 8, summary):
        assert not ended, 'something after the end of the data'; r = Bytes(c)
        if first: assert op == HEADER and r.text() == 'ros2', 'no header'; library = r.text(); r.done(); first = False; continue
        if waiting is not None and op != MESSAGE_INDEX: assert not waiting, 'a topic without its index'; waiting = None
        if op == CHUNK:
            t0, t1, full, crc, how, part = r.num('Q'), r.num('Q'), r.num('Q'), r.num('I'), r.text(), r.take(r.num('Q')); r.done()
            assert how == '' and full == len(part) and crc == zlib.crc32(part), "a chunk's sum is wrong"; waiting, times = {}, []
            for p, o, m, _ in records(part, 0, len(part)):
                if o != MESSAGE: inside(o, m); continue
                q = Bytes(m); ch, seq, t, sent = q.num('H'), q.num('I'), q.num('Q'), q.num('Q'); assert ch in channels and sent == t
                x = decode(schemas[channels[ch][1]][1], m[q.at:], channels[ch][0])
                assert seq == heard.get(ch, 0), 'a message is missing'; heard[ch] = seq + 1
                messages.append((ch, t, x)); times.append(t); waiting.setdefault(ch, []).append((t, p))
            assert (min(times), max(times)) == (t0, t1); chunks.append(dict(t=(t0, t1), at=at, size=size, places=[], indexed=0, full=full))
        elif op == MESSAGE_INDEX:
            ch, list_ = r.num('H'), r.pairs('Q', 'Q'); r.done(); assert waiting.pop(ch) == list_, 'an index points elsewhere'; chunks[-1]['places'].append((ch, at)); chunks[-1]['indexed'] += size
        elif op == METADATA: notes.append((at, size, r.text(), dict(r.pairs('s', 's')))); r.done()
        elif op == DATA_END: assert len(c) == 4; ended = True
        else: inside(op, c)
    assert ended and messages == sorted(messages, key=lambda m: m[1]), 'the messages are not in order of time'

    groups, seen, k, m = [], {SCHEMA: 0, CHANNEL: 0}, 0, 0
    for at, op, c, size in records(b, summary, offsets):
        if not groups or groups[-1][0] != op: assert op not in [g[0] for g in groups], 'the summary is not in groups'; groups.append([op, at, 0])
        groups[-1][2] += size; r = Bytes(c)
        if op in seen: assert raw[(op, struct.unpack_from('<H', c)[0])] == c, 'the summary says otherwise'; seen[op] += 1
        elif op == STATISTICS:
            total, ns, nc, na, nm, nk, t0, t1, by = r.num('Q'), r.num('H'), r.num('I'), r.num('I'), r.num('I'), r.num('I'), r.num('Q'), r.num('Q'), dict(r.pairs('H', 'Q')); r.done()
            assert (total, ns, nc, na, nm, nk) == (len(messages), len(schemas), len(channels), 0, len(notes), len(chunks)) and by == heard
            assert not messages or (t0, t1) == (messages[0][1], messages[-1][1])
        elif op == CHUNK_INDEX:
            q = chunks[k]; k += 1; got = (r.num('Q'), r.num('Q')), r.num('Q'), r.num('Q'), r.pairs('H', 'Q'), r.num('Q'), r.text(), r.num('Q'), r.num('Q'); r.done()
            assert got == (q['t'], q['at'], q['size'], q['places'], q['indexed'], '', q['full'], q['full']), 'a chunk is not where the summary says'
        elif op == METADATA_INDEX: got = r.num('Q'), r.num('Q'), r.text(); r.done(); assert got == notes[m][:3]; m += 1
        else: raise AssertionError(f'record {op} in the summary')
    assert (seen[SCHEMA], seen[CHANNEL], k, m) == (len(schemas), len(channels), len(chunks), len(notes)), 'the summary leaves something out'
    said = [struct.unpack('<BQQ', c) for _, op, c, _ in records(b, offsets, foot) if op == SUMMARY_OFFSET]; assert said == [tuple(g) for g in groups], "the summary's parts are elsewhere"
    return dict(library=library, chunks=len(chunks), about={n[2]: n[3] for n in notes}, messages=messages, topics={i: (t, schemas[s][0]) for i, (t, s) in channels.items()})


if __name__ == '__main__':
    F = read(open(sys.argv[1], 'rb').read()); T0 = F['messages'][0][1] if F['messages'] else 0
    if len(sys.argv) > 2:
        for ch, t, x in F['messages']:
            if F['topics'][ch][0] == sys.argv[2]: print(json.dumps([(t - T0) / 1e9, x]))
    else:
        by = {i: [m for m in F['messages'] if m[0] == i] for i in F['topics']}
        print(json.dumps(dict(library=F['library'], chunks=F['chunks'], about=F['about'], start=T0,
                              topics={t: dict(schema=s, messages=len(by[i]), first=by[i][0][2], last=by[i][-1][2]) for i, (t, s) in F['topics'].items()})))
