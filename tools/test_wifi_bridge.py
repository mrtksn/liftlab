#!/usr/bin/env python3
"""runner/ground/wifi_bridge.py on this computer: a WebSocket client as the page, UDP sockets as dfb_pi's lab and command
ports. Datagrams both ways, commands and their replies as JSON, the hello; pages from elsewhere and a second page
refused; ping; a close. And the map program beside the page (/map): what each may say, what both hear, the line kept when the
page goes, a new page a new caller, one that hangs no hindrance. (With the link program in between: tools/test_link.py.)
python3 tools/test_wifi_bridge.py"""
import base64, json, os, socket, struct, sys, threading, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'runner', 'ground'))
import wifi_bridge as W

def ws_connect(port, origin='https://mrtksn.github.io', path='/'):
    s = socket.create_connection(('127.0.0.1', port), timeout=3)
    key = base64.b64encode(os.urandom(16)).decode()
    s.sendall((f'GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
               f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n' + (f'Origin: {origin}\r\n' if origin else '') + '\r\n').encode())
    head = b''
    while b'\r\n\r\n' not in head:
        d = s.recv(1);
        if not d: break
        head += d
    status = head.split(b'\r\n')[0].decode()
    if ' 101 ' in status: assert W.accept_key(key).encode() in head, 'Sec-WebSocket-Accept'
    return s, status

def send(s, op, payload):
    mask = os.urandom(4); n = len(payload)
    head = struct.pack('!BB', 0x80 | op, 0x80 | n) if n < 126 else struct.pack('!BBH', 0x80 | op, 0x80 | 126, n)
    s.sendall(head + mask + bytes(c ^ mask[i & 3] for i, c in enumerate(payload)))

def recv(s):
    def take(n):
        b = b''
        while len(b) < n:
            d = s.recv(n - len(b))
            if not d: raise EOFError
            b += d
        return b
    b0, b1 = take(2); n = b1 & 0x7F
    if n == 126: n = struct.unpack('!H', take(2))[0]
    assert not b1 & 0x80, 'the server does not mask'
    return b0 & 0x0F, take(n)

def main():
    drone = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); drone.bind(('127.0.0.1', 0)); drone.settimeout(3)
    lab = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); lab.bind(('127.0.0.1', 0)); lab.settimeout(3)
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); cmd.bind(('127.0.0.1', 0)); cmd.settimeout(3)
    logs = []
    B = W.Bridge(drone.getsockname(), 0, ['https://other.example'], log=logs.append, lab_port=lab.getsockname()[1], command_port=cmd.getsockname()[1])
def udp(timeout=3):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(('127.0.0.1', 0)); s.settimeout(timeout); return s

def main():
    lab, cmd = udp(), udp()
    B = W.Bridge('127.0.0.1', 0, ['https://other.example'], log=lambda *a: None, lab_port=lab.getsockname()[1], command_port=cmd.getsockname()[1])
    threading.Thread(target=B.serve_forever, daemon=True).start()
    try:
        # origins, and the one path
        assert W.origin_ok('https://liftlab.fly') and W.origin_ok('https://mrtksn.github.io') and W.origin_ok('http://localhost:8765') and W.origin_ok('http://127.0.0.1') and W.origin_ok('null')
        assert not W.origin_ok('https://evil.example') and not W.origin_ok('https://liftlab.fly.evil.example') and not W.origin_ok('http://localhost.evil.example') and not W.origin_ok(None)
        for origin in ('https://evil.example', None): _, st = ws_connect(B.port, origin, '/lab'); assert ' 403 ' in st, st
        _, st = ws_connect(B.port); assert ' 101 ' not in st, st
        print('origins: LiftLab, local pages and --origin allowed; others, and other paths, refused')
        # the hello, then datagrams both ways
        L, st = ws_connect(B.port, 'http://localhost:8765', '/lab'); assert ' 101 ' in st, st
        op, hello = recv(L); h = json.loads(hello)
        assert op == 1 and h['lab'] == '127.0.0.1:%d' % lab.getsockname()[1] and h['commands'] == '127.0.0.1:%d' % cmd.getsockname()[1], hello
        up = [b'p\0\0\0' + os.urandom(k * 37 % 1037) for k in range(1, 40)]
        for x in up: send(L, 2, x)
        got = [lab.recvfrom(4096) for _ in up]; back = got[0][1]
        assert [g[0] for g in got] == up, 'one message, one datagram, in order'
        for k in range(10): lab.sendto(b'b\x05\0\0' + bytes([k]) * 1396, back)   # (full batches from the Pi: 1400 bytes)
        for k in range(10): op, d = recv(L); assert op == 2 and d == b'b\x05\0\0' + bytes([k]) * 1396
        print('datagrams: 39 up and 10 full ones down, one message each, unchanged')
        stranger = udp(); stranger.sendto(b'x' * 20, back); stranger.close()
        lab.sendto(b'after', back); op, d = recv(L); assert d == b'after', d
        print('a datagram from elsewhere: not passed to the page')
        # commands
        send(L, 1, json.dumps({'command': 'status'}).encode()); c, cmd_back = cmd.recvfrom(600); assert c == b'status\n', c
        send(L, 1, json.dumps({'command': 'arm\nfly'}).encode()); send(L, 1, b'not json')
        cmd.sendto(b'status: ok\n', cmd_back); op, d = recv(L); assert op == 1 and json.loads(d) == {'reply': 'status: ok'}, d
        cmd.settimeout(0.3)
        try: cmd.recvfrom(600); assert False, 'a command with a line break (or not JSON) went'
        except socket.timeout: pass
        print('commands and replies as JSON, one line each')
        # a second page, ping, a close, the next page
        _, st = ws_connect(B.port, 'http://localhost:8765', '/lab'); assert ' 409 ' in st, st
        send(L, 9, b'hi'); op, d = recv(L); assert op == 10 and d == b'hi'
        send(L, 8, struct.pack('!H', 1000)); op, _ = recv(L); assert op == 8
        L.close(); time.sleep(0.3)
        p, st = ws_connect(B.port, 'http://localhost:8765', '/lab'); assert ' 101 ' in st, st; recv(p); p.close()
        print('a second page refused; ping answered; after a close the next page connects')
        time.sleep(0.3); lab.settimeout(3); cmd.settimeout(3); beside(B, lab, cmd)
    finally:
        B.close()
    print('wifi bridge: ok')

def quiet(s, secs=0.3):
    """Nothing comes there for a while."""
    s.settimeout(secs)
    try: d = s.recvfrom(4096)[0]; assert False, d
    except socket.timeout: pass
    finally: s.settimeout(3)

def told(s, key):
    """The next words with this in them."""
    while True:
        op, d = recv(s)
        if op == 1 and key in json.loads(d): return json.loads(d)[key]

def beside(B, lab, cmd):
    """The map program on the page's line."""
    say = lambda s, **m: send(s, 1, json.dumps(m).encode()); quiet(lab)
    for origin in ('http://localhost:8765', 'https://liftlab.fly', 'null'): _, st = ws_connect(B.port, origin, '/map'); assert ' 403 ' in st, st
    P, st = ws_connect(B.port, 'http://localhost:8765', '/lab'); assert ' 101 ' in st, st; recv(P)
    M, st = ws_connect(B.port, None, '/map'); assert ' 101 ' in st, st; h = json.loads(recv(M)[1]); n0 = h['page']; assert n0 >= 1 and h['lab'], h
    _, st = ws_connect(B.port, None, '/map'); assert ' 409 ' in st, st
    print('the map program: no page gets there, one at a time, told that a page is there')
    # the hello: the page's, with what the map needs besides (five a second at least ten; the values it left out)
    hello = b'h\2\5\1' + struct.pack('<6I', 0xFFFFFFFF, 0, 1, 1, 0, 2)
    send(P, 2, hello); d, page = lab.recvfrom(4096); assert d == hello, d
    say(M, needs=dict(hz=10, keep=[0, 0, 6, 2, 0, 0x81])); d, _ = lab.recvfrom(4096); want = b'h\2\x0a\1' + struct.pack('<6I', 0xFFFFFFFF, 0, 7, 3, 0, 0x83); assert d == want, d
    send(P, 2, hello); assert lab.recvfrom(4096)[0] == want
    send(P, 2, b'h\2\0' + hello[3:]); assert lab.recvfrom(4096)[0] == b'h\2\0' + want[3:]      # (0: as fast as it comes)
    for old in (b'h\0\0\0', b'h\1\x14\0'): send(P, 2, old); assert lab.recvfrom(4096)[0] == old   # (an older Pi's: all values go)
    print('the hello: the page\'s, with the telemetry the map needs added')
    # what the drone says: to both, as it is; what each may say
    lab.sendto(b'b\1\0\0' + bytes(900), page)
    for s in (P, M): op, d = recv(s); assert op == 2 and d == b'b\1\0\0' + bytes(900)
    say(M, command='space map 15 2 0 0 AB'); c, at = cmd.recvfrom(600); assert c == b'space map 15 2 0 0 AB\n', c
    cmd.sendto(b'space: navigation off\n', at)
    for s in (P, M): assert told(s, 'reply') == 'space: navigation off'
    for bad in ('arm', 'fly', 'space', 'spaceship on', 'space off\nfly'): say(M, command=bad)
    for bad in (b'f\x11\0\0\2\0\0\0', b'f\x10\0\0' + bytes(20), b'h\0\0\0', b'p\0\0\0', b'g\1\0\0' + bytes(8)): send(M, 2, bad)
    quiet(cmd); quiet(lab); print('the map program sends its map, and nothing else: no Run, no sticks, no program')
    # pictures: one asks at a time, the map program when it does
    send(P, 2, b'v\3\x50\0\0\x50'); assert lab.recvfrom(4096)[0] == b'v\3\x50\0\0\x50'
    send(M, 2, b'v\4\xa0\0\1\x50'); assert lab.recvfrom(4096)[0] == b'v\4\xa0\0\1\x50'; send(P, 2, b'v\3\x50\0\0\x50'); quiet(lab)
    # the page quiet, and gone: told; the line stays, the hello goes on, the next page is another caller
    send(P, 2, hello); lab.recvfrom(4096); t = time.time(); assert told(M, 'page') == 0; assert 1.7 < time.time() - t < 2.6, time.time() - t
    send(P, 2, hello); lab.recvfrom(4096); assert told(M, 'page') == n0
    send(P, 8, struct.pack('!H', 1000)); recv(P); P.close(); t = time.time(); assert told(M, 'page') == 0 and time.time() - t < 0.5
    for _ in range(3): d, a = lab.recvfrom(4096); assert d == want and a == page, d
    lab.sendto(b'still', page); assert recv(M) == (2, b'still')
    P, st = ws_connect(B.port, 'http://localhost:8765', '/lab'); assert ' 101 ' in st, st; recv(P); assert told(M, 'page') == n0 + 1
    send(P, 2, hello); d, a = lab.recvfrom(4096); assert d == want and a != page, 'the same caller'; page = a
    lab.sendto(b'both', page); assert recv(M) == (2, b'both') and recv(P) == (2, b'both')
    print('the page gone: the map program knows at once and keeps the line; the next page is a new caller')
    # one that hangs: the other hears everything; it gets the newest once it is back
    n = 6000; got = []
    def hear():
        while len(got) < n: got.append(recv(M)[1])
    M.settimeout(10); th = threading.Thread(target=hear); th.start()
    for k in range(n):
        lab.sendto(struct.pack('<I', k) + bytes(1396), page)
        if k % 40 == 39: time.sleep(0.004)
    th.join(20); assert len(got) > 0.98 * n and struct.unpack('<I', got[-1][:4])[0] == n - 1, len(got)
    late = [struct.unpack('<I', recv(P)[1][:4])[0]]
    while late[-1] != n - 1: late.append(struct.unpack('<I', recv(P)[1][:4])[0])
    assert late == sorted(late) and 100 < len(late) < n, len(late)
    print(f'a page that hangs: the map program hears on ({len(got)} of {n}); back, the page has the newest ({len(late)})')
    # the map program gone: the page's hello is its own again. Both gone: the line is given up
    M.close(); time.sleep(0.3); send(P, 2, hello); assert lab.recvfrom(4096)[0] == hello; P.close(); time.sleep(0.6); quiet(lab, 1.3)
    M, st = ws_connect(B.port, None, '/map'); h = json.loads(recv(M)[1]); assert h['page'] == 0, h; assert lab.recvfrom(4096)[0] == b'h\1\0\1'; M.close(); time.sleep(0.3)
    print('the map program alone: the stream is there for it too')

if __name__ == '__main__':
    main()
