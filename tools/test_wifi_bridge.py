#!/usr/bin/env python3
"""runner/ground/wifi_bridge.py on this computer: a WebSocket client as the page, UDP sockets as dfb_pi's lab and command
ports. Datagrams both ways, commands and their replies as JSON, the hello; pages from elsewhere and a second page
refused; ping; a close. (With the link program in between: tools/test_link.py.) python3 tools/test_wifi_bridge.py"""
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
    finally:
        B.close()
    print('wifi bridge: ok')

if __name__ == '__main__':
    main()
