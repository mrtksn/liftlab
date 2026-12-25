#!/usr/bin/env python3
"""runner/pi/suite/liftlab (LiftLab on the drone's computer), without a Pi: liftlab.conf read and checked, the systemd
units written from it (paths, quoting, conflicts), apply (units written, removed, enabled, started), migrate from the
earlier layout (~/dfb, dfb.service, ~/liftlab-bench), dfb_pi's status read, and the health checks. systemctl and
sudo are stand-ins here. Python 3 alone: python3 tools/test_pi_suite.py"""
import importlib.machinery, importlib.util, os, sys, tempfile, types
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / 'runner' / 'pi' / 'suite' / 'liftlab'

def load(root, units):
    os.environ['LIFTLAB_HOME'] = str(root); os.environ['LIFTLAB_UNIT_DIR'] = str(units)
    loader = importlib.machinery.SourceFileLoader('liftlab_' + str(abs(hash(str(root)))), str(SRC))
    spec = importlib.util.spec_from_loader(loader.name, loader); m = importlib.util.module_from_spec(spec); loader.exec_module(m)
    return m

def fake_systemd(m, units):
    """sudo and systemctl as a dict of unit states; tee/rm on the unit folder do the file operations."""
    st = {}; calls = []
    def sudo(argv, check=True, input=None):
        calls.append(argv)
        if argv[0] == 'tee': Path(argv[1]).write_text(input)
        elif argv[0] == 'rm': Path(argv[-1]).unlink(missing_ok=True)
        elif argv[0] == 'systemctl':
            verb, *rest = argv[1:]
            for u in [r for r in rest if r.endswith('.service')]:
                s = st.setdefault(u, {'Id': u, 'ActiveState': 'inactive', 'SubState': 'dead', 'UnitFileState': 'disabled', 'NRestarts': '0'})
                if verb in ('start', 'restart'): s['ActiveState'] = 'active'
                if verb == 'stop': s['ActiveState'] = 'inactive'
                if verb == 'enable': s['UnitFileState'] = 'enabled'
                if verb == 'disable': s['UnitFileState'] = 'disabled'
                if '--now' in rest: s['ActiveState'] = 'inactive' if verb == 'disable' else 'active'
        return types.SimpleNamespace(returncode=0, stdout='', stderr='')
    m.sudo = sudo
    m.systemctl = lambda *a, check=True: sudo(['systemctl', *a], check)
    m.unit_state = lambda svcs: {s.unit: dict(st[s.unit]) for s in svcs if s.unit in st}
    return st, calls

def main():
    tmp = Path(tempfile.mkdtemp()); root = tmp / 'liftlab'; units = tmp / 'units'; root.mkdir(); units.mkdir()
    m = load(root, units)

    # liftlab.conf: read and checked
    (root / 'liftlab.conf').write_text('[liftlab]\nuser = pilot\n\n[flight]\ncommand = bin/dfb_pi --nav drone.dnc --bind "my phrase" --radio wifi,sta\nworkdir = design\nboot = yes\nprobe = dfb_pi 14560\n\n'
                                       '[bench]\ncommand = python3 -u apps/bench/server.py\nboot = no\nrestart = on-failure\nconflicts = flight\n')
    cp = m.read_conf(); sv = {s.name: s for s in m.services(cp)}
    assert list(sv) == ['flight', 'bench'] and sv['flight'].boot and not sv['bench'].boot and sv['bench'].conflicts == ['flight']
    assert m.run_user(cp) == 'pilot'
    for bad, why in (('[x y]\ncommand = a\n', 'a name'), ('[x]\nboot = yes\n', 'no command'), ('[x]\ncommand = a\nrestart = sometimes\n', 'restart')):
        (tmp / 'bad.conf').write_text(bad)
        try: m.services(m.read_conf(tmp / 'bad.conf')); assert False, bad
        except SystemExit as e: assert why in str(e), e
    print('liftlab.conf: read; a bad name, no command, an unknown restart refused')

    # the units: the program from the folder, the arguments as given (quoted for systemd), the working folder, conflicts
    u = m.unit_text(sv['flight'], 'pilot', all_names=['flight', 'bench'])
    assert f'ExecStart={root.resolve()}/bin/dfb_pi --nav drone.dnc --bind "my phrase" --radio wifi,sta' in u, u
    assert f'WorkingDirectory={(root / "design").resolve()}' in u and 'User=pilot' in u and 'Restart=always' in u and 'WantedBy=multi-user.target' in u
    ub = m.unit_text(sv['bench'], 'pilot', all_names=['flight', 'bench'])
    assert 'Conflicts=liftlab-flight.service' in ub and 'Restart=on-failure' in ub and ('ExecStart=/' in ub), ub
    assert m.sd_quote('a b') == '"a b"' and m.sd_quote('50%') == '50%%' and m.sd_quote('$HOME') == '$$HOME' and m.sd_quote('x"y') == '"x\\"y"'
    assert 'RestartSec=5' in u
    assert 'CPUScheduling' not in u and 'OOMScoreAdjust' not in u and 'StartLimitIntervalSec=0' in u.split('[Service]')[0]
    cp = m.read_conf(); cp['flight']['priority'] = '20'
    assert 'CPUSchedulingPolicy=fifo\nCPUSchedulingPriority=20' in m.unit_text(m.services(cp)[0], 'pilot')
    assert 'OOMScoreAdjust=-900' in m.unit_text(m.services(cp)[0], 'pilot')
    for wrong in ('0', '50', 'high'):
        cp['flight']['priority'] = wrong
        try: m.services(cp); raise AssertionError('priority ' + wrong + ' taken')
        except SystemExit as e: assert 'priority' in str(e)
    print('units: the program from the folder, quoted arguments, its working folder, user, restart, conflicts')

    # apply: written, enabled and started (boot = yes), the others written only; again: nothing; a stale one removed
    st, calls = fake_systemd(m, units)
    said = m.apply(quiet=True)
    assert (units / 'liftlab-flight.service').exists() and (units / 'liftlab-bench.service').exists()
    assert st['liftlab-flight.service']['UnitFileState'] == 'enabled' and st['liftlab-flight.service']['ActiveState'] == 'active', st
    assert st.get('liftlab-bench.service', {}).get('ActiveState', 'inactive') == 'inactive'
    n = len(calls); said2 = m.apply(quiet=True)
    assert not [c for c in calls[n:] if c[0] == 'tee' or c[1:2] in (['start'], ['restart'], ['enable'])], calls[n:]
    m.systemctl('stop', 'liftlab-flight.service'); m.apply(quiet=True)
    assert st['liftlab-flight.service']['ActiveState'] == 'inactive', 'stopped by hand: apply leaves it stopped'
    (units / 'liftlab-old.service').write_text('x'); m.apply(quiet=True)
    assert not (units / 'liftlab-old.service').exists()
    m.set_boot('bench', True)
    assert 'boot = yes' in (root / 'liftlab.conf').read_text().split('[bench]')[1] and st['liftlab-bench.service']['UnitFileState'] == 'enabled'
    print('apply: written, enabled and started once; nothing the second time; stopped by hand stays stopped; stale units removed; boot on')

    # while the drone's program runs: nothing the flight needs stops, whoever asks
    esp = ['program running']; real_probe = m.probe
    m.probe = lambda s, timeout=0.4: m.dfb_status(f"the ESP32 runtime {esp[0]}; telemetry age 0.02 s; step 5, loop 90 us") if s.probe.startswith('dfb_pi') else None
    cp = m.read_conf(); cp['flow'] = {'command': 'bin/dfb_flow', 'boot': 'yes', 'priority': '30'}; cp['link'] = {'command': 'bin/dfb_link air', 'boot': 'yes'}; cp['bench']['boot'] = 'no'; m.write_conf(cp)
    st['liftlab-bench.service']['ActiveState'] = 'inactive'; m.apply(quiet=True); m.cmd_ctl('start', 'flight')
    active = lambda: sorted(u[8:-8] for u, x in st.items() if x['ActiveState'] == 'active')
    assert active() == ['flight', 'flow', 'link'], active()
    def refused(f):
        n = len(calls)
        try: f(); return False
        except RuntimeError as e: assert 'Stop motors first' in str(e), e; return not [c for c in calls[n:] if c[0] != 'systemctl' or c[1] in ('start', 'stop', 'restart', 'disable')]
    for what, f in (('stop flight', lambda: m.cmd_ctl('stop', 'flight')), ('restart the camera', lambda: m.cmd_ctl('restart', 'flow')), ('start bench (it would stop flight)', lambda: m.cmd_ctl('start', 'bench')),
                    ('stop all', lambda: m.cmd_ctl('stop', 'all')), ('reboot', lambda: m.computer('reboot')), ('remove flight', lambda: m.cmd_remove('flight'))): assert refused(f), what
    assert 'flight' in m.read_conf()
    # dfb_pi on but silent: it may be flying
    P0 = m.probe; m.probe = lambda s, timeout=0.4: {'ok': False, 'text': m.NO_STATUS} if s.probe.startswith('dfb_pi') else None
    try: m.cmd_ctl('stop', 'flight'); assert False, 'stopped a flight program that does not answer'
    except RuntimeError as e: assert 'may be flying' in str(e) and '--force' in str(e), e
    late = [0]
    def slow(s, timeout=0.4): late[0] += 1; return {'ok': False, 'text': m.NO_STATUS} if late[0] < 3 else P0(s)
    m.probe = slow; assert refused(lambda: m.cmd_ctl('stop', 'flight')) and late[0] == 3, 'a late answer is an answer'
    m.probe = P0
    # two commands at once: one after the other
    import threading, time
    inside = [0, 0]; S0 = m.systemctl
    def slowly(*a, **k):
        if a[0] == 'start': inside[0] += 1; inside[1] = max(inside[1], inside[0]); time.sleep(0.1); inside[0] -= 1
        return S0(*a, **k)
    m.systemctl = slowly; T = [threading.Thread(target=lambda: m.cmd_ctl('start', 'link')) for _ in range(4)]
    for t in T: t.start()
    for t in T: t.join()
    m.systemctl = S0; assert inside[1] == 1, f'{inside[1]} at once'
    m.cmd_ctl('restart', 'link'); m.cmd_ctl('start', 'all'); assert active() == ['flight', 'flow', 'link'], 'what the flight does not need restarts; all: without bench, which would stop flight'
    cp = m.read_conf(); cp['flow']['command'] = 'bin/dfb_flow --fps 20'; m.write_conf(cp); assert refused(lambda: m.apply(quiet=True)), 'a changed setting'
    was = dict(cp['flight']); cp.remove_section('flight'); m.write_conf(cp); assert refused(lambda: m.apply(quiet=True)), 'flight taken out by hand'
    cp['flight'] = was; m.write_conf(cp); assert 'flow: restarted (its unit changed)' in m.apply(quiet=True, force=True), 'forced'
    esp[0] = 'outputs held'; m.cmd_ctl('restart', 'flight'); m.cmd_ctl('start', 'bench'); assert 'bench' in active(), 'stopped motors: as asked'
    m.cmd_ctl('stop', 'bench'); cp = m.read_conf(); cp.remove_section('flow'); cp.remove_section('link'); m.write_conf(cp); m.apply(quiet=True); m.probe = real_probe
    print("while the drone's program runs: stop, restart, a conflicting start, apply, remove, reboot refused; --force; not for the rest")

    # migrate: from ~/dfb and dfb.service and ~/liftlab-bench, into the folder; nothing deleted
    home = tmp / 'home'; (home / 'dfb' / 'runner' / 'pi').mkdir(parents=True); (home / 'liftlab-bench').mkdir()
    for f in ('drone.dnc', 'drone.dfa', 'drone.dlc'): (home / 'dfb' / f).write_text(f)
    (home / 'dfb' / 'runner' / 'pi' / 'dfb_pi').write_text('binary'); (home / 'liftlab-bench' / 'server.py').write_text('print()')
    old = tmp / 'old.service'; old.write_text('[Service]\nExecStart=/home/pi/dfb/runner/pi/dfb_pi --nav drone.dnc --no-navigation --tuning drone.dft --radio wifi,sta --bind liftlab\n')
    root2 = tmp / 'liftlab2'; root2.mkdir(); m2 = load(root2, units); fake_systemd(m2, units)
    m2.cmd_migrate(home=home, old_unit=old)
    c2 = m2.read_conf(); s2 = {s.name: s for s in m2.services(c2)}
    assert set(s2) == {'flight', 'bench', 'link', 'jobs'}, list(s2)
    assert s2['flight'].command == 'bin/dfb_pi --nav drone.dnc' and s2['flight'].workdir == 'design' and s2['flight'].boot
    assert s2['bench'].conflicts == ['flight'] and not s2['bench'].boot
    assert (root2 / 'design' / 'drone.dnc').read_text() == 'drone.dnc' and (root2 / 'bin' / 'dfb_pi').exists() and (root2 / 'src' / 'runner' / 'pi' / 'dfb_pi').exists()
    assert (home / 'liftlab-bench').is_symlink() and (root2 / 'apps' / 'bench' / 'server.py').exists() and (home / 'dfb' / 'drone.dnc').exists() and old.exists()
    assert 'already' not in ' '.join(m2.cmd_migrate(home=home, old_unit=old)) and set(x.name for x in m2.services()) == {'flight', 'bench', 'link', 'jobs'}
    print('migrate: the design, dfb_pi, the source, the bench panel moved in (a link left); [flight] from dfb.service; again: nothing new')

    # the health monitor an older liftlab.conf has: gone
    c2 = m2.read_conf(); c2['monitor'] = {'command': './liftlab watch', 'boot': 'yes'}; m2.write_conf(c2)
    assert '[monitor] removed' in ' '.join(m2.cmd_migrate(home=home, old_unit=old)) and 'monitor' not in [x.name for x in m2.services()]

    # the flight first, then the camera (which was niced); a priority someone set stays
    c2 = m2.read_conf(); c2['flow'] = {'command': 'nice -n 10 bin/dfb_flow --send 127.0.0.1:14560', 'boot': 'yes'}; del c2['flight']['priority']; m2.write_conf(c2); m2.cmd_migrate(home=home, old_unit=old)
    c2 = m2.read_conf(); assert c2['flight']['priority'] == '40' and c2['flow']['priority'] == '30' and c2['flow']['command'] == 'bin/dfb_flow --send 127.0.0.1:14560', dict(c2['flow'])
    c2['flight']['priority'] = '20'; c2['flow']['priority'] = '7'; m2.write_conf(c2); m2.cmd_migrate(home=home, old_unit=old); c2 = m2.read_conf()
    assert c2['flight']['priority'] == '40' and c2['flow']['priority'] == '7', 'the first 20 moves up; another stays'
    c2['flow']['priority'] = ''; m2.write_conf(c2); assert m2.cmd_migrate(home=home, old_unit=old) == [] and m2.read_conf()['flow']['priority'] == ''
    c2 = m2.read_conf(); c2.remove_section('flow'); m2.write_conf(c2)

    # a command from before in a liftlab.conf (an option with a value, one without, and those that stay): a copy kept, once
    c2 = m2.read_conf(); was = 'bin/dfb_pi --nav drone.dnc --airframe drone.dfa --pi drone.dlc --tuning drone.dft --radio wifi,sta --bind liftlab --no-learning --range tof250:/dev/i2c-1:0x52 --takeoff-height 0.6'
    c2['flight']['command'] = was; m2.write_conf(c2); said = ' '.join(m2.cmd_migrate(home=home, old_unit=old))
    assert m2.services()[0].command == 'bin/dfb_pi --nav drone.dnc --range tof250:/dev/i2c-1:0x52' and '[flight]' in said and was in (root2 / 'liftlab.conf.before').read_text(), said
    assert m2.cmd_migrate(home=home, old_unit=old) == []
    print("migrate: dfb_pi's options from before taken out of liftlab.conf, the file as it was kept beside it")

    # the cheap look between systemd's: the cgroup's processes, the boot link; systemd itself once per max_age
    cg = tmp / 'cgroup'; (cg / 'liftlab-flight.service').mkdir(parents=True); (cg / 'liftlab-flight.service' / 'cgroup.procs').write_text(f'{os.getpid()}\n')
    (cg / 'liftlab-bench.service').mkdir(); (cg / 'liftlab-bench.service' / 'cgroup.procs').write_text('')
    m.CGROUP = cg; (units / 'multi-user.target.wants').mkdir(exist_ok=True)
    (units / 'multi-user.target.wants' / 'liftlab-flight.service').write_text('link')
    asked = []; m.unit_state = lambda svcs: (asked.append(1), {s.unit: {'Id': s.unit, 'ActiveState': 'failed', 'NRestarts': '3', 'MainPID': '0'} for s in svcs})[1]
    m.forget_state(); svs = m.services()
    a1 = m.live_state(svs); a2 = m.live_state(svs)
    assert len(asked) == 1, 'systemd asked once in max_age'
    assert a1['liftlab-flight.service']['ActiveState'] == 'active' and a1['liftlab-flight.service']['MainPID'] == str(os.getpid()) and a1['liftlab-flight.service']['UnitFileState'] == 'enabled', a1
    assert a1['liftlab-bench.service']['ActiveState'] == 'failed' and a1['liftlab-bench.service']['NRestarts'] == '3', 'no processes: systemd\'s word (failed) kept'
    m.forget_state(); m.live_state(svs); assert len(asked) == 2, 'after an action: systemd asked again'
    print('the cheap look: running from the cgroup, at boot from the link, systemd once a while and after actions')

    # dfb_pi's status
    d = m.dfb_status("the ESP32 runtime program running; telemetry age 0.02 s; step 5720, loop 112 us; outputs 1000 1180 1000 1000; the Pi's program: running; flow camera reading; rangefinder: 0.42 m")
    assert d['ok'] and d['esp32'] == 'runtime program running' and d['pi'] == 'running' and d['outputs'] == [1000, 1180, 1000, 1000], d
    assert 'ESP32 runtime program running' in d['text'] and 'Pi program: running' in d['text'], d
    d = m.dfb_status("the ESP32 runtime not heard yet; the Pi's program: none; flow camera not heard; rangefinder: none")
    assert not d['ok'] and 'Pi program' not in d['text'] and 'outputs' not in d, d
    assert m.dfb_status('the ESP32 runtime outputs held; telemetry age 0.02 s')['ok']
    assert not m.dfb_status('the ESP32 runtime telemetry stale; telemetry age 1.20 s')['ok']
    d = m.dfb_status("the ESP32 runtime online without a program; telemetry age 0.01 s; outputs; the Pi's program: none; the ESP32 said 3 s ago: set rate: 1000")
    assert d['ok'] and d['esp32_said'] == 'set rate: 1000' and d['esp32_said_s'] == 3 and d['outputs'] == [], d
    print("dfb_pi's status: the ESP32's runtime, the Pi's program, the outputs; not heard is a problem")

    # the power monitor: in the status, and liftlab power's lines and CSV
    pw = "power: channel 1 second pack 3.91 V 0.62 A 40 mAh, channel 2 motors' pack 3.72 V 8.25 A 512 mAh"
    st = m.dfb_status("the ESP32 runtime program running; telemetry age 0.01 s; step 10, loop 90 us; outputs 1300 1310 1300 1290; the Pi's program: none; " + pw)
    assert [c['what'] for c in st['power']] == ['second pack', "motors' pack"] and st['power'][1]['a'] == 8.25 and st['power'][1]['mah'] == 512 and st['outputs'] == [1300, 1310, 1300, 1290], st
    assert "motors' pack 3.72 V 8.25 A 512 mAh" in st['text']
    with tempfile.TemporaryDirectory() as td:
        m.dfb_service = lambda name=None: (types.SimpleNamespace(name='flight'), 14560)
        clock = [0.0]; lines = []
        def send(port, text):
            assert port == 14560
            return pw if text == 'power' else st['raw']
        def sleep(s): clock[0] += s
        n = m.cmd_power(None, 0.25, td + '/run.csv', 1.0, send=send, now=lambda: clock[0], sleep=sleep, out=lines.append)
        rows = Path(td + '/run.csv').read_text().splitlines()
        assert n == 4 and len(lines) == 4 and "8.25 A" in lines[0] and 'outputs 1300 1310 1300 1290' in lines[0], lines
        assert rows[0] == 't_s,ch1_volts,ch1_amps,ch1_mah,ch2_volts,ch2_amps,ch2_mah,out1,out2,out3,out4' and rows[1].split(',')[5] == '8.25' and len(rows) == 5, rows
        lines.clear(); m.cmd_power(None, 0.25, None, 0.5, send=lambda p, t: 'power: nothing from the ESP32\'s power monitor yet (pmon= set?)' if t == 'power' else '', now=lambda: clock[0], sleep=sleep, out=lines.append)
        assert lines and 'nothing from' in lines[0], lines
    print("the power monitor: in dfb_pi's status; liftlab power's lines and CSV (volts, amps, mAh, the ESP32's outputs)")

    # dfb_send over UDP, against a stand-in dfb_pi
    import socket, threading
    srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); srv.bind(('127.0.0.1', 0)); port = srv.getsockname()[1]
    def echo():
        b, a = srv.recvfrom(512); srv.sendto(b'you said ' + b, a)
    threading.Thread(target=echo, daemon=True).start()
    assert m.dfb_send(port, 'health') == 'you said health'
    assert m.dfb_send(port, 'health', timeout=0.2) is None, 'nobody answers: None'
    assert m.dfb_port(types.SimpleNamespace(probe='dfb_pi 14560')) == 14560 and m.dfb_port(types.SimpleNamespace(probe='tcp 8766')) is None
    print('send: a command to dfb_pi over UDP and its answer; none is None')

    # health
    sy = {'power_raw': 0x50005, 'temp_c': 80, 'mem_avail_mb': 30, 'disk_pct': 95, 'wifi': ('wlan0', 20, -85)}
    progs = [{'name': 'flight', 'installed': True, 'boot': True, 'state': 'failed', 'result': 'exit-code', 'sub': 'failed', 'probe': None, 'up_s': None},
             {'name': 'link', 'installed': True, 'boot': True, 'state': 'active', 'result': '', 'sub': 'running', 'probe': {'ok': False, 'text': 'no answer to status'}, 'up_s': 30},
             {'name': 'bench', 'installed': False, 'boot': False, 'state': 'inactive', 'result': '', 'sub': '', 'probe': None, 'up_s': None}]
    pr = m.problems({'system': sy, 'programs': progs}); txt = ' | '.join(t for _, t in pr)
    for want in ('under-voltage now', 'throttled', '80', 'memory', 'disk 95%', 'Wi-Fi weak', 'flight: failed', 'link: no answer', 'bench: not set up'):
        assert want in txt, (want, txt)
    assert pr[0][0] == 2
    ok = m.problems({'system': {'power_raw': 0, 'temp_c': 50, 'mem_avail_mb': 300, 'disk_pct': 40, 'wifi': ('wlan0', 90, -50)}, 'programs': []})
    assert ok == [], ok
    print('health: under-voltage, throttling, heat, memory, disk, weak Wi-Fi, a stopped program, a probe without answer, not set up')
    control_screen(m, root)
    print('pi suite: ok')

def control_screen(m, root):
    """Enter on dfb_pi: the control screen against a stand-in dfb_pi (its status port, its lab port: the hello, the
    watch, the hand-over, the telemetry, the note with the program's panel, the knobs, Run and Stop), keys from a script."""
    import json, socket, struct, threading, time, zlib, types
    panel = {'knobs': [{'name': 'arm', 'kind': 'switch', 'pilot': 'arm', 'tag': 'Flight', 'label': 'Arm'},
                       {'name': 'keepme', 'kind': 'switch', 'keep': True, 'value': 1, 'tag': 'Flight', 'label': 'Steady (kept)'},
                       {'name': 'thr', 'min': 0, 'max': 1, 'value': 0, 'keep': False, 'tag': 'Flight', 'label': 'manual throttle'},
                       {'name': 'climb', 'stick': 'climb', 'min': -1, 'max': 1, 'value': 0, 'tag': 'Sticks'},
                       {'name': 'roll', 'stick': 'roll', 'min': -1, 'max': 1, 'value': 0, 'tag': 'Sticks'},
                       {'name': 'level', 'kind': 'button', 'tag': 'Calibration', 'label': 'Set level'},
                       {'name': 'kp', 'min': 0, 'max': 10, 'value': 3, 'tag': 'Tuning'},
                       {'name': 'motor', 'test': 'motor', 'min': 0, 'max': 5, 'value': 0},
                       {'name': 'testThr', 'test': 'throttle', 'min': 0, 'max': 0.8, 'value': 0}, {'name': 'lean', 'from': 'pi', 'value': 0.2}],
             'show': ['mode', 'roll', 'pitch', 'cal'], 'attitude': {'roll': 'roll', 'pitch': 'pitch', 'units': 'deg', 'when': {'show': 'cal', 'is': 2}},
             'pi': {'show': ['phase']}}
    NK = 10; ARM, KEEP, THR, CLIMB, ROLL, LEVEL, KP, MOTOR, TTHR, LEAN = range(1, 11)   # (a frame: seq, then the knobs)
    PROG = 4321
    note = zlib.compressobj(9, zlib.DEFLATED, -15); note = note.compress(json.dumps({'v': 1, 'id': PROG, 'program': {'panel': json.dumps(panel)}, 'design': {'channels': [{'kind': 'esc', 'min': 1070, 'max': 1940, 'name': n} for n in ('FL', 'FR', 'RR', 'RL')]}}).encode() * 1) + note.flush()
    F = {'knobs': [], 'ctl': [], 'hellos': 0, 'flags': 4 | 1, 'other': None, 'peer': None, 'watch': None, 'watch_knobs': False, 'lock': None, 'given': 0,
         'page_vals': [1, 1, 0.3, 0, 0, 0, 3, 0, 0, 0.2]}
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); cmd.bind(('127.0.0.1', 0))
    lab = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); lab.bind(('127.0.0.1', 0)); lab.settimeout(0.02)
    stop = threading.Event()
    def status():
        while not stop.is_set():
            cmd.settimeout(0.1)
            try: b, a = cmd.recvfrom(512)
            except OSError: continue
            who = F['lock'] or (None if F['other'] else F['peer'])
            peer = f'{who[0]}:{who[1]}' if who else F['other']
            cmd.sendto(f"the ESP32 runtime program running; the Pi's program: loaded{'; LiftLab: ' + peer + ' listens' if peer else ''}".encode(), a)
    def labd():
        t_tel = 0; seq = 0
        while not stop.is_set():
            try:
                d, a = lab.recvfrom(4096)
                if d[:2] == b'w\x01': F['lock'] = a
                elif d[:2] == b'w\x02':
                    F['given'] += bool(F['lock']); F['lock'] = None
                    if F['peer'] == a: F['peer'] = None
                elif d[:1] == b'w': F['watch'] = a; F['watch_knobs'] = bool(d[2] & 1)
                elif d[:1] == b'h': F['hellos'] += 1; F['peer'] = a; lab.sendto(b'i\x01\x0a\x01' + struct.pack('<4I', 1024, 40000, 921600, 2 | 128), a)
                elif d[:4] == b'l\x00\x00\x00': lab.sendto(b'l\x00\x01\x00' + struct.pack('<7I', 0, 0, 0, 0, 0, 0, 777) + bytes(16), a)
                elif d[:2] == b'l\x05' and d[3] == 1:
                    nid, off = struct.unpack_from('<II', d, 4)
                    for k in range(d[2]):
                        o = off + 1280 * k
                        if o > len(note): break
                        lab.sendto(b'L\x01' + struct.pack('<HII', min(1280, len(note) - o), nid, o) + note[o:o + 1280], a)
                elif d[:2] == b'f\x10': F['knobs'].append((struct.unpack('<I%df' % NK, d[4:]), F['lock'] == a))
                elif d[:2] == b'f\x11':
                    c = struct.unpack('<I', d[4:8])[0]; F['ctl'].append(c)
                    F['flags'] = 4 | 1 if c == 1 else 4 if c == 2 else F['flags']
            except OSError: pass
            page = F['other'] and not F['lock']
            to = F['watch'] if page else F['lock'] or F['peer']
            if to and time.monotonic() - t_tel > 0.05:
                t_tel = time.monotonic(); n = 11 + 21 + 4 + 4
                f = [0.0] * n; f[0] = 100; f[1] = 1.5; f[2] = F['flags']; f[8] = PROG; f[9] = 4; f[10] = 4; f[11 + 4] = 1; f[11 + 6] = 9.81; f[11 + 17] = 15.9
                f[32:36] = [550.0, 1505.0, 1940.0, 1070.0]; f[36:40] = [3, 5.0, -2.0, 2]
                pi = [0.0] * (11 + 21 + 1 + 1); pi[9] = 1; pi[10] = 1; pi[33] = 7
                recs = b''
                if page:   # (the page chose: the IMU and the shown roll left out, as lab_tap.h sends it)
                    mk = [0x1FFFFF & ~0x7E, 0xF, 0xF & ~0x2]; h = [x for g in mk for x in (g & 0xFFFF, g >> 16)]
                    kept = f[:11] + [f[11 + i] for i in range(21) if mk[0] >> i & 1] + f[32:36] + [f[36], f[38], f[39]]
                    b = struct.pack('<11f6I%df' % (len(kept) - 11), *kept[:11], *h, *kept[11:]); recs += struct.pack('<BBHI', 0xA8, 0, len(b), 0) + b
                    b = struct.pack('<%df' % len(pi), *pi); recs += struct.pack('<BBHI', 0xA4, 0, len(b), 0) + b
                else:
                    for typ, v in ((0x8B, f), (0xA4, pi)):
                        b = struct.pack('<%df' % len(v), *v); recs += struct.pack('<BBHI', typ, 0, len(b), 0) + b
                lab.sendto(b'b\x02\x00\x00' + recs, to)
                if page and F['watch_knobs']: seq += 1; lab.sendto(b'f\x10\x00\x00' + struct.pack('<I%df' % NK, seq, *F['page_vals']), to)   # (the page's knobs, mirrored)
    for fn in (status, labd): threading.Thread(target=fn, daemon=True).start()

    class Scr:
        def __init__(s, keys): s.keys = keys; s.text = {}; s.t0 = time.monotonic(); s.wait = 0.05; s.seen = []
        def getmaxyx(s): return (40, 150)
        def erase(s): s.text = {}
        def addnstr(s, y, x, t, n, a=0): s.text[y] = (s.text.get(y, '').ljust(x) + t[:n])
        def refresh(s): s.seen.append(s.screen())
        def move(s, y, x): pass
        def timeout(s, ms): s.wait = 0.05 if ms < 0 else ms / 1000
        def screen(s): return '\n'.join(s.text[k] for k in sorted(s.text))
        def getch(s):
            time.sleep(s.wait)
            if time.monotonic() - s.t0 > 10: raise AssertionError(f'stuck waiting (keys left {s.keys[:2]}):\n' + s.screen())   # (a failure that says what it saw)
            if not s.keys: return 27
            at, k = s.keys[0]
            ok = at(s) if callable(at) else time.monotonic() - s.t0 >= at
            if not ok: return -1
            s.keys.pop(0); return k
    cur = types.SimpleNamespace(A_REVERSE=1, A_BOLD=2, A_DIM=4, KEY_UP=259, KEY_DOWN=258, KEY_LEFT=260, KEY_RIGHT=261, KEY_PPAGE=339, KEY_NPAGE=338, KEY_ENTER=343, KEY_BTAB=353)
    sv = types.SimpleNamespace(name='flight', command=f'bin/dfb_pi --lab-port {lab.getsockname()[1]}')
    (root / 'design').mkdir(exist_ok=True)
    show = os.environ.get('SHOW_SCREEN')
    last = lambda: F['knobs'][-1][0] if F['knobs'] else None
    has = lambda t: (lambda s: t in s.screen())
    def settle(): time.sleep(0.25)   # (the stand-in reads the screen's last datagrams)

    # 1. nobody else: the screen shows; m takes the controls for the motor test (props off), ↑ ×5 is 10%, 2, Stop
    seen = {}
    def ready(s): seen['first'] = s.screen(); return 'Steady' in s.screen() and 'roll' in s.screen() and 'FL' in s.screen()
    scr = Scr([(ready, ord('m')), (0, ord('y'))] + [(0, cur.KEY_UP)] * 5 + [(lambda s: last() and abs(last()[TTHR] - 0.08) < 1e-6, ord('2')),
              (lambda s: last()[MOTOR] == 2, ord(' ')), (lambda s: last()[TTHR] == 0 and last()[MOTOR] == 0, 27), (0, 27)])
    m.control(scr, sv, cmd.getsockname()[1], cur); settle()
    t1 = seen['first']
    if show: print(t1)
    assert 'OUTPUTS HELD' in t1 and 'gyro' in t1 and '+9.81' in t1 and '15.90 V' in t1, t1
    assert 'FL [' in t1 and '  0%   550' in t1 and ' 50%  1505' in t1 and '100%  1940' in t1, t1
    assert 'roll  [' in t1 and '+5.0°' in t1 and '-2.0°' in t1, t1                       # (the attitude, from the panel's attitude: calibrated)
    assert '○ Arm' in t1 and 'manual throttle [' in t1 and 'climb [' in t1 and '‹Set level›' in t1 and 'kp' not in t1, t1   # (the controls; not the tuning)
    assert 'motor test' in t1 and 'Tab Enter controls' in t1, t1
    assert json.loads((root / 'design' / 'program-note.json').read_text())['id'] == PROG, 'the note kept for when dfb_pi starts again'
    ks = [k for k, _ in F['knobs']]; assert ks and all(mine for _, mine in F['knobs']), 'knobs only after taking the controls'
    assert ks[0][1:] == (0, 1, 0, 0, 0, 0, 3, 0, 0, pytest_approx(0.2)), ks[0]      # (safe: Arm off, the kept switch as it was)
    assert any(k[MOTOR] == 1 and abs(k[TTHR] - 0.08) < 1e-6 and k[ARM] == 0 for k in ks), 'motor 1 at 10% of the test throttle (0.8), disarmed'
    assert any(k[MOTOR] == 2 for k in ks) and 1 in F['ctl'] and ks[-1][TTHR] == 0, ks[-1]
    assert all(k[ARM] == 0 for k in ks) and [x for x, y in zip(ks, ks[1:]) if y[0] != x[0] + 1] == [], 'Arm never on; the sequence counts up'
    assert F['given'] == 1 and F['lock'] is None, 'leaving gives the controls back'
    n = len(F['knobs']); time.sleep(0.3); assert len(F['knobs']) == n, 'out of the screen: no knobs'
    print('control screen: gauges, attitude, outputs, the controls from the panel; the motor test takes the controls (10% = 0.08, 2, Stop), gives them back')

    # 2. driving from here: Tab Enter (Arm asks twice), w the climb stick, a button pressed, Run; leaving with Arm on asks
    F['knobs'].clear(); F['ctl'].clear()
    scr = Scr([(has('Tab Enter'), ord('g')), (lambda s: 2 in F['ctl'], 10), (has('Enter again'), 10), (lambda s: last()[ARM] == 1, ord('w')),
               (lambda s: last()[CLIMB] > 0, 9), (0, 9), (0, 9), (0, 9), (0, 9), (0, 10), (lambda s: last()[LEVEL] == 1, 9), (lambda s: last()[LEVEL] == 0, 27), (has('leave?'), ord('y'))])
    m.control(scr, sv, cmd.getsockname()[1], cur); settle()
    ks = [k for k, _ in F['knobs']]
    assert ks[0][ARM] == 0 and any(k[ARM] == 1 for k in ks) and abs(max(k[CLIMB] for k in ks) - 0.1) < 1e-6, ks[-1]
    assert any(k[LEVEL] == 1 for k in ks) and ks[-1][LEVEL] == 0 and F['given'] == 2 and all(k[KEEP] == 1 for k in ks), ks[-1]
    assert any('controls: this screen' in t and '● Arm' in t for t in scr.seen), 'the header says who drives; Arm on shows'
    print('control screen: g Run takes the controls; Tab Enter: Arm (twice), a button pressed; w the climb stick; leaving with Arm on asks')

    # 3. a LiftLab page drives: the screen watches (its knobs live, what it left out blank), Stop goes; t takes them as they are
    F['other'] = '192.168.1.20:5000'; F['knobs'].clear(); F['ctl'].clear(); h0 = F['hellos']; seen.clear()
    def watching(s): seen['w'] = s.screen(); return 'controls: LiftLab 192.168.1.20' in s.screen() and '● Arm' in s.screen() and '1505' in s.screen()
    scr = Scr([(watching, ord(' ')), (lambda s: 1 in F['ctl'], ord('g')), (0.3, ord('t')), (has('Take the controls'), ord('y')),
               (lambda s: len(F['knobs']) > 3, 27), (has('leave?'), ord('y'))])
    m.control(scr, sv, cmd.getsockname()[1], cur); settle()
    tw = seen['w']
    if show: print(tw)
    assert 'x [            ]' in tw and '–' in tw and 'manual throttle [####' in tw, tw          # (the gyro left out by the page: blank; its throttle 0.3)
    ks = [k for k, _ in F['knobs']]
    assert F['ctl'][:1] == [1] and ks and ks[0][ARM] == 1 and abs(ks[0][THR] - 0.3) < 1e-6, (F['ctl'], ks[:1])   # (taken as the page had them: no jump)
    assert all(mine for _, mine in F['knobs']) and F['given'] == 3, 'knobs only once taken; given back on leaving'
    print('control screen: while LiftLab drives it watches its knobs live; Stop goes; t takes them as they are; given back')
    stop.set()

def pytest_approx(v):
    class A:
        def __eq__(s, o): return abs(o - v) < 1e-6
        def __repr__(s): return f'≈{v}'
    return A()

if __name__ == '__main__':
    main()
