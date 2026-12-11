#!/usr/bin/env python3
"""LiftLab's tests, side by side, and only the ones a change can have touched.

  python3 tools/test.py             the tests whose files changed since they last passed
  python3 tools/test.py --all       every one (what CI runs)
  python3 tools/test.py flight rt   those with these words in their name, changed or not
  python3 tools/test.py --list      their names, and which would run

A test that passed is remembered with the files it read and what was in them (.test-cache.json, not in git): while
those are the same it isn't run again. The files are found out, not listed by hand: the compiler says which a C test is
made of, and a Node test's reads are watched (tools/test_reads.cjs). A Python or shell test names its own (reads=).
The browser tests (tools/*.cjs) need Chrome and run by hand.
"""
import argparse, concurrent.futures as cf, glob, hashlib, json, os, re, shlex, subprocess, sys, tempfile, threading, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CACHE = ROOT / '.test-cache.json'
UB, ASAN = '-fsanitize=undefined', '-fsanitize=address,undefined'
FC = '-Irunner -Irunner/fc'
NOUNUSED = '-Wno-unused-parameter'
TESTS = []   # { name, sh, reads, after, alone, cost }

def add(name, sh, reads=(), after=(), cost=1):
    TESTS.append(dict(name=name, sh=sh, reads=list(reads), after=list(after), cost=cost))

def c(name, src, flags='', args='', after=(), cost=1, opt=''):
    """A C test: built (-Wall -Wextra -Werror), then run. $T: the folder of this run."""
    add(name, f'${{CC:-cc}} {opt} -Wall -Wextra -Werror {flags} {src} -lm -o $T/{name}.bin && $T/{name}.bin {args}', after=after, cost=cost)

def node(name, args='', after=(), cost=1):
    add(name.replace('test_', ''), f'node tools/{name}.js {args}', after=after, cost=cost)

RADIO = 'runner/fc/plink.c runner/fc/radio_link.c runner/fc/crsf.c runner/fc/tlm_crsf.c runner/fc/tlm_core.c runner/fc/rc_core.c runner/fc/pickup_core.c'
HOST = 'runner/rn_host.c runner/rn.c'
RT = 'runner/fc/rt_core.c runner/rn.c'

add('assets', 'python3 tools/stamp_ui_assets.py --check', ['tools/stamp_ui_assets.py', '*.html', 'css/**', 'js/**'])
add('driver_presets_sync', 'python3 tools/sync_driver_presets.py --check', ['tools/sync_driver_presets.py', 'js/**', 'runner/fc/**', 'tools/**'])
add('build_ground', 'sh runner/ground/build.sh', cost=4)
add('build_pi', 'sh runner/pi/build.sh', cost=3)

for n in ('room_route hardware_wiring sensor_cal flow_cal drone_attitude board_pinouts power_packs agent_hardware '
          'driver_presets flight_physics mixer learning wasm_meter fc_bench position_hold position_hold_pi gyro_spectrum starter_program ui_words').split():
    node('test_' + n)
for n, cost in (('tune_suggest', 8), ('autotune', 4), ('fly_commands', 3), ('fly_to', 3), ('calibration', 2), ('board_install', 2)): node('test_' + n, cost=cost)
PARTS = 4
for i in range(1, PARTS + 1): add(f'flight_pi_{i}', f'node tools/test_flight_pi.js {i}/{PARTS}', cost=9)

c('learning_native', 'tools/test_learning_native.c runner/fc/fc_core.c runner/fc/nav_core.c runner/fc/map_core.c ' + HOST + ' runner/pi/rn_builtin_pi.c', f'{NOUNUSED} {UB} {FC}', opt='-O1', cost=4)
# the hardware's measured tuning, and the Pi's command client
TUNE = 'runner/fc/autotune_core.c runner/fc/learn_core.c runner/fc/fc_core.c runner/fc/nav_core.c runner/fc/map_core.c ' + HOST
TFLAGS = f'-pthread -O1 -Wall -Wextra -Werror {NOUNUSED} {UB} {FC}'
add('hardware_tuning_math', f'${{CC:-cc}} {TFLAGS} tools/autotune_math_probe.c {TUNE} -lm -o $T/math.bin && node tools/test_hardware_tuning.js $T/math.bin', cost=9)
c('hardware_tuning_flight', f'tools/test_hardware_autotune.c {TUNE} runner/fc/super_core.c runner/fc/radio_link.c runner/rn_link.c runner/rn_builtin.c', f'-pthread {NOUNUSED} {UB} {FC}', opt='-O1', cost=20)
c('hardware_tuning_pi', 'tools/test_pi_tuning.c runner/rn.c runner/rn_link.c', f'-pthread {NOUNUSED} {UB} {FC}', opt='-O1')
add('dfb_pi_warnings', f'${{CC:-cc}} {TFLAGS} -c runner/pi/dfb_pi.c -o $T/dfb_pi.o')
add('pi_control', 'python3 tools/test_pi_control.py', ['tools/test_pi_control.py', 'runner/pi/*.py'])

# the camera, who flies, the map, the sensors
c('flow', 'runner/fc/test_flow.c runner/fc/flow_core.c', f'{UB} -Irunner/fc')
c('flow_in', 'runner/pi/test_flow_in.c runner/pi/flow_in.c', UB)
c('who', 'runner/fc/test_who.c runner/fc/rc_core.c runner/fc/pickup_core.c', f'{UB} {FC}')
c('map', 'runner/fc/test_map.c runner/fc/map_core.c runner/rn.c', f'{ASAN} {FC}', cost=2)
c('frame_out', 'runner/pi/test_frame_out.c runner/pi/frame_out.c', ASAN)
c('gyro_zero', 'tools/test_gyro_zero.c', f'{UB} -Irunner/fc')
c('range_tof250', 'runner/pi/test_range_tof250.c', f'{ASAN} -Irunner/fc')
c('serial_tx', 'runner/pi/test_serial_tx.c runner/rn_link.c', f'{ASAN} -Irunner')
c('esp_sleep', 'runner/pi/test_esp_sleep.c runner/rn_link.c', f'{NOUNUSED} {ASAN} {FC}')
c('accel_readout', 'tools/test_accel_readout.c', UB)
c('sensor_drivers', 'tools/test_sensor_drivers.c', f'{UB} -Irunner/fc -Irunner', cost=2)

# the radios and the bus
c('plink', 'runner/fc/test_plink.c ' + RADIO, f'{UB} {FC}', cost=2)
c('pserial', 'runner/fc/test_pserial.c runner/fc/pframe.c ' + RADIO, f'{UB} {FC}', cost=2)
c('clink', 'runner/fc/test_clink.c runner/fc/clink.c ' + RADIO, f'{UB} {FC}', cost=2)
c('nrf24', 'runner/fc/test_nrf24.c runner/fc/nrf24.c runner/fc/clink.c ' + RADIO, f'{UB} {FC}', cost=2)
c('lmux', 'runner/fc/test_lmux.c runner/fc/lmux.c ' + RADIO, f'{UB} {FC}', cost=2)
c('peer', 'runner/fc/test_peer.c runner/fc/peer.c ' + RADIO, f'{UB} {FC}', cost=2)
c('fleet', 'runner/fc/test_fleet.c runner/fc/fleet_core.c runner/fc/fleet_link.c runner/fc/peer.c ' + RADIO + ' runner/fc/nav_core.c runner/fc/map_core.c runner/fc/fc_core.c ' + HOST + ' runner/rn_builtin.c', f'{UB} {FC}', cost=4)
c('esp_radio', 'runner/esp_radio/test_esp_radio.c runner/esp_radio/usb_split.c runner/fc/crsf.c', f'{UB} {FC}')
c('bus', 'runner/fc/test_bus.c runner/fc/bus.c', f'{UB} {FC}')
c('file_rx', 'runner/fc/test_file_rx.c runner/fc/file_rx.c runner/fc/tlm_core.c runner/fc/fc_core.c ' + HOST + ' runner/rn_builtin.c', f'{UB} {FC}', cost=2)
c('spin', 'runner/fc/test_spin.c runner/fc/spin_core.c runner/fc/fc_core.c ' + HOST + ' runner/rn_builtin.c', f'{UB} {FC}', cost=2)
add('prog_data', 'node tools/prog_test_data.js $T/prog')
c('prog', 'runner/fc/test_prog.c runner/fc/prog_core.c runner/fc/bus.c ' + HOST, f'{UB} -Irunner', '$T/prog/prog.rnp', after=['prog_data'], cost=2)
c('mqtt', 'tools/test_mqtt_min.c runner/fc/mqtt_min.c runner/rn_link.c', f'{ASAN} {FC} -Itools', cost=9)
c('escsniff', 'tools/test_escsniff.c runner/escsniff/main/sniff_core.c', f'{UB} -Irunner/escsniff/main')
for chip in ('ESP32', 'ESP32S3', 'ESP32C3'): c('motors_' + chip.lower(), 'tools/test_motor_outputs.c', f'{UB} -DCONFIG_IDF_TARGET_{chip}=1 -Itools/pwm-stubs {FC}')

# the runtime: its programs, in JS and C, and through a real dfb_pi
node('test_rt_program', '$T', cost=2)
c('rt_flow', 'runner/fc/test_rt_flow.c', f'{ASAN} {FC}')
c('rt', 'runner/fc/test_rt.c ' + RT, f'{NOUNUSED} {ASAN} {FC}', '$T', after=['rt_program'], cost=2)
c('rt_pi', 'runner/fc/test_rt.c ' + RT, f'{NOUNUSED} {ASAN} -DRT_OUT_CAP=32 {FC}', '$T', after=['rt_program'], cost=2)
add('rt_lab', '${CC:-cc} -O2 -DRT_OUT_CAP=32 ' + FC + f' runner/pi/test_rt_lab.c {RT} runner/rn_link.c -lm -lutil -o $T/rt_lab.bin && $T/rt_lab.bin $T/rt_test.rnp runner/pi/dfb_pi',
    after=['rt_program', 'build_pi'], cost=30)
node('test_flight_log', '$T', after=['rt_lab'])   # (reads the log rt_lab got from a real dfb_pi)
c('flight_log_pi', 'runner/pi/test_flight_log.c', f'{NOUNUSED} {ASAN} {FC}')

add('wifi_bridge', 'python3 tools/test_wifi_bridge.py', ['tools/test_wifi_bridge.py', 'runner/ground/*.py', 'defaults/site.json'], cost=2)
add('pi_suite', 'python3 tools/test_pi_suite.py', ['tools/test_pi_suite.py', 'runner/pi/suite/**', 'runner/pi/*.py', 'runner/ground/*.py', 'tools/*.sh'], cost=2)

# ── which files a test read ──
INCLUDE = re.compile(r'^\s*#\s*include\s*"([^"]+)"', re.M)
def c_reads(sh):
    """The C sources of a command (or of the build script it runs), and what they include, from the folders it looks in."""
    words, at, seen = sh.split(), ROOT, set()
    if words[0] == 'sh' and words[1].endswith('build.sh'):
        f = ROOT / words[1]; at = f.parent; seen.add(f); words = re.sub(r'#.*|[;"]', ' ', f.read_text()).split()
    dirs = [at / w[2:] for w in words if w.startswith('-I')]; todo = [at / w for w in words if w.endswith('.c')]
    while todo:
        f = todo.pop().resolve()
        if f in seen or not f.is_file(): continue
        seen.add(f)
        for inc in INCLUDE.findall(f.read_text(errors='replace')): todo += [d / inc for d in [f.parent, *dirs] if (d / inc).is_file()]
    return seen
def digest(files):
    h = {}
    for f in files:
        try: h[f] = hashlib.sha1((ROOT / f).read_bytes()).hexdigest()[:16]
        except (FileNotFoundError, IsADirectoryError): h[f] = None
    return h
def inside(paths):
    out = set()
    for p in paths:
        try: r = str(Path(p).resolve().relative_to(ROOT))
        except ValueError: continue
        if not r.startswith(('.git/', 'node_modules/', '.test-cache')): out.add(r)
    return out
def globbed(t): return inside(f for g in t['reads'] for f in glob.glob(str(ROOT / g), recursive=True) if os.path.isfile(f) and not is_built(f))
IGNORED = None
def is_built(f):   # (a program a build left there is nobody's source)
    global IGNORED
    if IGNORED is None:
        r = subprocess.run(['git', 'ls-files', '-z', '--others', '--ignored', '--exclude-standard'], cwd=ROOT, capture_output=True, text=True)
        IGNORED = {str(ROOT / x) for x in r.stdout.split('\0') if x}
    return str(f) in IGNORED or '__pycache__' in str(f)

def fresh(t, cache, by):
    """It passed: the same test, on the same files, with what it needs the same too."""
    e = cache.get(t['name'])
    if not e or e['sh'] != t['sh'] or not all(fresh(by[d], cache, by) for d in t['after']): return False
    return not (globbed(t) | inside(c_reads(t['sh']))) - set(e['files']) and digest(e['files']) == e['files']

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('words', nargs='*'); ap.add_argument('--all', action='store_true'); ap.add_argument('--list', action='store_true')
    ap.add_argument('-j', type=int, default=os.cpu_count() or 4, help='how many at a time'); ap.add_argument('-v', action='store_true', help='what each one said, too')
    a = ap.parse_args()
    try: cache = json.loads(CACHE.read_text())
    except (OSError, ValueError): cache = {}
    by = {t['name']: t for t in TESTS}
    want = {t['name'] for t in TESTS if (any(w in t['name'] for w in a.words) if a.words else a.all or not fresh(t, cache, by))}
    if a.words and not want: sys.exit('no test is called that (--list)')
    if a.list:
        for t in TESTS: print(('run   ' if t['name'] in want else 'same  ') + t['name'])
        return
    run = set(want)
    while True:   # (and those that make what they need)
        more = {d for n in run for d in by[n]['after']} - run
        if not more: break
        run |= more
    if not run: print(f'all {len(TESTS)} passed already, on these files'); return
    t0 = time.time(); fails = []; done = {n: threading.Event() for n in run}; bad = set(); lock = threading.Lock()
    with tempfile.TemporaryDirectory(prefix='liftlab-tests-') as T:
        def one(t):
            n = t['name']; dep = [d for d in t['after'] if d in bad]
            if dep: return n, None, 0, f'not run: {dep[0]} failed'
            reads = Path(T) / f'{n}.reads'; before = globbed(t) | inside(c_reads(t['sh'])); sums = digest(before)
            env = {**os.environ, 'T': T, 'TEST_READS': str(reads), 'NODE_OPTIONS': f'--require {shlex.quote(str(ROOT / "tools/test_reads.cjs"))}', 'PYTHONDONTWRITEBYTECODE': '1'}
            s = time.time()
            try: p = subprocess.run(['bash', '-c', t['sh']], cwd=ROOT, env=env, capture_output=True, text=True, errors='replace', timeout=600); code, said = p.returncode, p.stdout + p.stderr
            except subprocess.TimeoutExpired: code, said = 1, 'took more than 10 minutes'
            took = time.time() - s
            seen = inside(reads.read_text().splitlines()) if reads.exists() else set()
            files = {**digest(f for f in seen if not is_built(ROOT / f)), **sums}
            with lock:
                if code == 0: cache[n] = {'sh': t['sh'], 'files': files}
                else: cache.pop(n, None)
            return n, code, took, said
        left = sorted((by[n] for n in run), key=lambda t: -t['cost'] - sum(by[x['name']]['cost'] for x in TESTS if t['name'] in x['after'])); going = {}
        with cf.ThreadPoolExecutor(a.j) as pool:
            while left or going:
                for t in list(left):
                    if len(going) >= a.j: break
                    if all(done[d].is_set() for d in t['after']): left.remove(t); going[pool.submit(one, t)] = t
                for f in cf.wait(going, return_when=cf.FIRST_COMPLETED).done:
                    going.pop(f); n, code, took, said = f.result()
                    if code != 0: bad.add(n); fails.append((n, said))
                    done[n].set()
                    print(f'{"ok  " if code == 0 else "FAIL"} {n} {took:.1f} s', flush=True)
                    if a.v and code == 0: print(said)
    CACHE.write_text(json.dumps(cache, indent=0, sort_keys=True))
    for n, said in fails: print(f'\n── {n} ──\n{said[-6000:]}')
    skipped = len(TESTS) - len(run)
    print(f'\n{len(run) - len(fails)} passed' + (f', {len(fails)} FAILED: {" ".join(n for n, _ in fails)}' if fails else '') + (f', {skipped} left out' + ('' if a.words else ' (nothing they read changed)') if skipped else '') + f', in {time.time() - t0:.0f} s')
    sys.exit(1 if fails else 0)
main()
