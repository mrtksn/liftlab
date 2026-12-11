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

    # migrate: from ~/dfb and dfb.service and ~/liftlab-bench, into the folder; nothing deleted
    home = tmp / 'home'; (home / 'dfb' / 'runner' / 'pi').mkdir(parents=True); (home / 'liftlab-bench').mkdir()
    for f in ('drone.dnc', 'drone.dfa', 'drone.dlc'): (home / 'dfb' / f).write_text(f)
    (home / 'dfb' / 'runner' / 'pi' / 'dfb_pi').write_text('binary'); (home / 'liftlab-bench' / 'server.py').write_text('print()')
    old = tmp / 'old.service'; old.write_text('[Service]\nExecStart=/home/pi/dfb/runner/pi/dfb_pi --nav drone.dnc --no-navigation --tuning drone.dft --radio wifi,sta --bind liftlab\n')
    root2 = tmp / 'liftlab2'; root2.mkdir(); m2 = load(root2, units); fake_systemd(m2, units)
    m2.cmd_migrate(home=home, old_unit=old)
    c2 = m2.read_conf(); s2 = {s.name: s for s in m2.services(c2)}
    assert set(s2) == {'flight', 'bench', 'link', 'monitor'}, list(s2)
    assert s2['flight'].command == 'bin/dfb_pi --nav drone.dnc' and s2['flight'].workdir == 'design' and s2['flight'].boot
    assert s2['bench'].conflicts == ['flight'] and not s2['bench'].boot and s2['monitor'].command == './liftlab watch'
    assert (root2 / 'design' / 'drone.dnc').read_text() == 'drone.dnc' and (root2 / 'bin' / 'dfb_pi').exists() and (root2 / 'src' / 'runner' / 'pi' / 'dfb_pi').exists()
    assert (home / 'liftlab-bench').is_symlink() and (root2 / 'apps' / 'bench' / 'server.py').exists() and (home / 'dfb' / 'drone.dnc').exists() and old.exists()
    assert 'already' not in ' '.join(m2.cmd_migrate(home=home, old_unit=old)) and set(x.name for x in m2.services()) == {'flight', 'bench', 'link', 'monitor'}
    print('migrate: the design, dfb_pi, the source, the bench panel moved in (a link left); [flight] from dfb.service; again: nothing new')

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
             {'name': 'monitor', 'installed': True, 'boot': True, 'state': 'active', 'result': '', 'sub': 'running', 'probe': {'ok': False, 'text': 'no answer to status'}, 'up_s': 30},
             {'name': 'bench', 'installed': False, 'boot': False, 'state': 'inactive', 'result': '', 'sub': '', 'probe': None, 'up_s': None}]
    pr = m.problems({'system': sy, 'programs': progs}); txt = ' | '.join(t for _, t in pr)
    for want in ('under-voltage now', 'throttled', '80', 'memory', 'disk 95%', 'Wi-Fi weak', 'flight: failed', 'monitor: no answer', 'bench: not set up'):
        assert want in txt, (want, txt)
    assert pr[0][0] == 2
    ok = m.problems({'system': {'power_raw': 0, 'temp_c': 50, 'mem_avail_mb': 300, 'disk_pct': 40, 'wifi': ('wlan0', 90, -50)}, 'programs': []})
    assert ok == [], ok
    print('health: under-voltage, throttling, heat, memory, disk, weak Wi-Fi, a stopped program, a probe without answer, not set up')
    print('pi suite: ok')

if __name__ == '__main__':
    main()
