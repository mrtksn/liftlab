"""a13_listen against a made-up camera board: a UDP board that passes packets on to a serial line, seen as edges."""
import importlib.util
import json
from pathlib import Path
import random
import socket
import threading
import unittest

spec = importlib.util.spec_from_file_location("a13_listen", Path(__file__).resolve().parent / "a13_listen.py")
listen = importlib.util.module_from_spec(spec)
spec.loader.exec_module(listen)

STATUS = bytes.fromhex("6502314631460000000000")


def wave(packets, baud, idle=1, every=55000, start=9000, ms=100, step=0.275):
    """Level changes of 8N1 packets, at the times the workbench's polling would see them."""
    bit, out, level = 1e6 / baud, [], idle
    for n, p in enumerate(packets):
        t = start + n * every
        for v in p:
            for b in [0] + [v >> i & 1 for i in range(8)] + [1]:
                want = b if idle else 1 - b
                if want != level and 0 <= t < ms * 1000:
                    out.append(((int(t / step) + 1) * step, want))
                level = want
                t += bit
    return out


def capture(lines, idles=(1, 1)):
    now, edges = [i for i in idles], []
    for t, ch, v in sorted((t, ch, v) for ch, line in enumerate(lines) for t, v in line):
        now[ch] = v
        edges.append([t, now[0] | now[1] << 1])
    return dict(initial=idles[0] | idles[1] << 1, duration=100000.0, edges=edges, sampleUs=0.275, full=False)


class FakeBench:
    """TX passes on the last packet the board got, without its first byte; RX is the flight board's status."""
    def __init__(self, board, baud): self.board, self.baud, self.asked = board, baud, []
    def command(self, cmd, **args): self.asked.append((cmd, args))
    def levels(self): return [dict(name=n, min=0, max=3100) for n, _ in listen.LINES]
    def capture(self):
        p = self.board.last
        if p: p = p[:9] + bytes.fromhex("770ecbffbeffffcbffbeff00ff99") + p[9:]      # as the real board does now and then
        return capture([wave([STATUS[1:]] * 2, self.baud, start=20000), wave([p[1:]] * 2 if p else [], self.baud)])


class FakeBoard:
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.s.bind(("127.0.0.1", 0)); self.s.settimeout(0.2)
        self.last, self.got, self.on, self.status = None, [], True, STATUS
        self.t = threading.Thread(target=self.run); self.t.start()
    def run(self):
        while self.on:
            try: d, a = self.s.recvfrom(64)
            except TimeoutError: continue
            self.got.append(d)
            if d[0] == 3: self.last = d; self.s.sendto(self.status, a)
    def stop(self): self.on = False; self.t.join(); self.s.close()


class DecodeTests(unittest.TestCase):
    def test_finds_speed_and_bytes(self):
        rnd = random.Random(1)
        for baud in (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600):
            for idle in (1, 0):
                packets = [bytes(rnd.randrange(256) for _ in range(20)) for _ in range(2)]
                r = listen.read_line([capture([wave(packets, baud, idle), []], (idle, 1))], 0)
                self.assertEqual((r["baud"], r["idle"], r["bad"]), (baud, idle, 0))
                self.assertEqual(r["packets"], [p.hex() for p in packets])

    def test_capture_that_starts_inside_a_packet(self):
        pkt = listen.pilot.control_packet()[1:]
        r = listen.read_line([capture([wave([pkt] * 3, 115200, start=-700), []])], 0)
        self.assertEqual(r["baud"], 115200)
        self.assertEqual(r["packets"][-1], pkt.hex())

    def test_motion_packets_from_the_real_board(self):
        self.assertEqual(listen.motion("770ecbffbeffffcbffbeff00ff99"), (-53, -66))
        self.assertEqual(listen.motion("770e3300b1ffff3300b1ff00ff99"), (51, -79))
        self.assertIsNone(listen.motion("770e3300b1ffff3300b1ff00fe99"))      # wrong checksum
        bench = type("Bench", (), dict(command=lambda *a, **k: None, capture=lambda self: capture(
            [[], wave([bytes.fromhex("770ecbffbeffffcbffbeff00ff99")] * 2, 115200)])))()
        seen = []
        rows = listen.watch(bench, 0.05, seen.append)
        self.assertEqual(rows[0][1:], [-53, -66]); self.assertIn("█│", seen[0])

    def test_split_joins_broken_packets_and_names_them(self):
        m, st = bytes.fromhex("770ecbffbeffffcbffbeff00ff99"), listen.pilot.control_packet(roll=0.5)[1:]
        self.assertEqual(listen.split(m[5:] + m + st + b"\x01\x02" + m + st[:7]),
                         [("edge", m[5:]), ("motion", m), ("sticks", st), ("other", b"\x01\x02"), ("motion", m), ("edge", st[:7])])
        bench = type("Bench", (), dict(command=lambda *a, **k: None, capture=lambda self: capture([[], wave([m, st], 115200, every=40000)])))()
        seen = []
        rows = listen.record(bench, 0.05, lambda s, **k: seen.append(s))
        self.assertEqual(len(seen), 1); self.assertIn("sticks  " + st.hex(), seen[0])
        self.assertEqual(listen.packets(rows[0][1], 1), [("motion", m), ("sticks", st)])
        inside = capture([[], wave([st[:7] + m + st[7:]], 115200)])      # a motion packet in the middle of the sticks'
        self.assertEqual(listen.packets(inside, 1), [("motion", m), ("sticks", st)])

    def test_recording_outlives_a_bad_window_and_a_pulled_cable(self):
        good = capture([[], wave([STATUS], 115200)])
        turns = iter([good, RuntimeError("Part of a capture got lost on USB"), TimeoutError("No answer"), good, OSError("gone")])
        def one(self):
            x = next(turns)
            if isinstance(x, Exception): raise x
            return x
        bench, said = type("Bench", (), dict(command=lambda *a, **k: None, capture=one))(), []
        rows = listen.record(bench, 5, lambda s, **k: said.append(s))
        self.assertEqual(len(rows), 2)
        self.assertEqual([("skipped" in s, "gone" in s) for s in said if "skipped" in s or "gone" in s], [(True, False)] * 2 + [(False, True)])

    def test_a_capture_with_lost_lines_is_an_error_the_recorder_skips(self):
        def reply(*lines):
            port = type("Port", (), dict(write=lambda self, d: None))(); left = [("@SB " + json.dumps(dict(l, id=1)) + "\n").encode() for l in lines]
            port.readline = lambda: left.pop(0) if left else b""
            return listen.Workbench(port)
        head, edges, end = dict(type="capture", count=1, initial=3), dict(type="edges", edges=[[1, 2]]), dict(type="captureEnd")
        self.assertEqual(reply(head, edges, end).command("capture")["edges"], [[1, 2]])
        for lost in ((edges, end), (end,), (head, end)):
            with self.assertRaises(RuntimeError): reply(*lost).command("capture")

    def test_quiet_lines(self):
        for level in (0, 1):
            r = listen.read_line([capture([[], []], (level, level))], 0)
            self.assertIsNone(r["baud"]); self.assertEqual(r["high"], level)


class RunTests(unittest.TestCase):
    def test_whole_run_finds_its_marks_and_sends_nothing_dangerous(self):
        board = FakeBoard()
        sender = listen.Sender("127.0.0.1", board.s.getsockname()[1])
        bench = FakeBench(board, 115200)
        try: run = listen.listen(bench, sender, count=2, say=lambda *_: None)
        finally: sender.stop(); board.stop()
        text, answers = listen.report(json.loads(json.dumps(run)))
        self.assertEqual(set(answers), {("TX pad", "sticks"), ("TX pad", "spare")})
        self.assertIn(STATUS.hex(), run["kinds"])
        self.assertTrue(any(STATUS[1:].hex() in t for t in text))
        for d in board.got:
            if d[0] == 3:
                self.assertEqual((d[5], d[7]), (0x80, 0))      # throttle in the middle, no take-off, land or stop
        for cmd, args in bench.asked:
            for c in args.get("channels", []): self.assertNotEqual(c["direction"], "out")


class BackBench(FakeBench):
    """The ESP32's pin on RX. The board gives the phone what follows a 66 with the right length, and nothing else."""
    def __init__(self, board, volts=3100): super().__init__(board, 115200); self.volts, self.data, self.pings = volts, None, 0
    def command(self, cmd, **args):
        self.asked.append((cmd, args))
        if cmd == "analog": return dict(points=[[0, 4000, self.volts]] * 4)
    def ping(self): self.pings += 1
    def send_back(self, data):
        self.data = data
        self.board.status = data if data and data[0] == 0x66 and data[1] == len(data) else STATUS
    def capture(self, outputs=False):
        assert outputs
        listen.time.sleep(0.01)
        return capture([wave([self.data] * 2, 115200) if self.data else [], wave([self.board.last[1:]], 115200) if self.board.last else []])


class BackTests(unittest.TestCase):
    def test_finds_what_gets_through_and_lets_go_of_the_pad(self):
        board = FakeBoard(); sender = listen.Sender("127.0.0.1", board.s.getsockname()[1]); bench = BackBench(board)
        try:
            while not sender.replies: sender.packet = listen.pilot.control_packet(); listen.time.sleep(0.01)
            rows = listen.back(bench, sender, 0.15, say=lambda *_, **k: None)
        finally: sender.stop(); board.stop()
        text, through = listen.back_report(json.loads(json.dumps(rows)))
        self.assertEqual(through, ["66 with its length", "66, 11 long"], text)
        self.assertNotIn("(0 times)", text[1])
        self.assertGreater(bench.pings, len(listen.BACK))
        self.assertEqual([c for c, _ in bench.asked[-2:]], ["stop", "configure"]); self.assertEqual(bench.asked[-1][1]["channels"][0]["direction"], "in")
        for d in board.got:
            if d[0] == 3: self.assertEqual((d[3:7], d[7]), (b"\x80" * 4, 0))

    def test_on_a_shared_line_it_speaks_and_lets_go(self):
        board = FakeBoard(); sender = listen.Sender("127.0.0.1", board.s.getsockname()[1]); bench = BackBench(board); bench.said = []
        bench.say_once = lambda d: (bench.said.append(d), BackBench.send_back(bench, d)); bench.send_back = None      # nothing may hold the line
        try:
            while not sender.replies: sender.packet = listen.pilot.control_packet(); listen.time.sleep(0.01)
            rows = listen.back(bench, sender, 0.15, say=lambda *_, **k: None, shared=True)
        finally: sender.stop(); board.stop()
        self.assertEqual(listen.back_report(rows)[1], ["66 with its length", "66, 11 long"])
        self.assertEqual(bench.asked[0][1]["channels"][0]["idle"], dict(kind="highz"))
        self.assertEqual(set(bench.said), {d for _, d in listen.BACK if d})

    def test_will_not_push_against_another_board(self):
        for volts, ok in ((3100, True), (2850, False), (200, False)):
            self.assertEqual(listen.back_ready(BackBench(None, volts))[2] is None, ok, volts)

    def test_everything_said_fits_the_workbench(self):
        for _, d in listen.BACK:
            if d: self.assertLessEqual(10 * len(d) + 13, 126)      # signalbench.c: 10 segments a byte, 13 for the 40 ms between


if __name__ == "__main__":
    unittest.main()
