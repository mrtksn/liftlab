#!/usr/bin/env python3
"""LiftLab's tests, side by side, and only the ones a change can have touched.

  python3 tools/test.py             the tests whose files changed since they last passed
  python3 tools/test.py --all       every one (what CI runs)
  python3 tools/test.py flight rt   those with these words in their name, changed or not
  python3 tools/test.py browser_    the page in Chrome: a minute at most for all of it (PAGE_S)
  python3 tools/test.py --list      their names, and which would run

A change to how the page looks takes seconds: browser_look and page_loads, and the words and tokens. The robots fly again when
the physics or a program changes, not when a button moves (PAGE in tools/headless.js); CI flies them all.

A test that passed is remembered with the files it read and what was in them (.test-cache.json, not in git): while
those are the same it isn't run again. The files are found out, not listed by hand: the compiler says which a C test is
made of, and a Node test's reads are watched (tools/test_reads.cjs). A Python or shell test names its own (reads=).
The browser tests need Chrome and Playwright (tools/browser.cjs): without them, and on CI, they are left out.
"""
import argparse, concurrent.futures as cf, glob, hashlib, json, os, re, shlex, subprocess, sys, tempfile, threading, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CACHE = ROOT / '.test-cache.json'
UB, ASAN = '-fsanitize=undefined', '-fsanitize=address,undefined'
FC = '-Irunner -Irunner/fc'
NOUNUSED = '-Wno-unused-parameter'
TESTS = []   # { name, sh, reads, after, cost, page }

def add(name, sh, reads=(), after=(), cost=1, page=False):
    TESTS.append(dict(name=name, sh=sh, reads=list(reads), after=list(after), cost=cost, page=page))

def c(name, src, flags='', args='', after=(), cost=1, opt=''):
    """A C test: built (-Wall -Wextra -Werror), then run. $T: the folder of this run."""
    add(name, f'${{CC:-cc}} {opt} -Wall -Wextra -Werror {flags} {src} -lm -o $T/{name}.bin && $T/{name}.bin {args}', after=after, cost=cost)

def node(name, args='', after=(), cost=1):
    add(name.replace('test_', ''), f'node tools/{name}.js {args}', after=after, cost=cost)

RT = 'runner/fc/rt_core.c runner/rn.c'

add('assets', 'python3 tools/stamp_ui_assets.py --check', ['tools/stamp_ui_assets.py', '*.html', 'css/**', 'js/**', 'survey/*.html', 'survey/*.js', 'survey/*.css'])
add('driver_presets_sync', 'python3 tools/sync_driver_presets.py --check', ['tools/sync_driver_presets.py', 'js/**', 'runner/fc/**', 'tools/**'])
add('build_pi', 'sh runner/pi/build.sh', cost=3)
if (ROOT / '.venv/bin/python').exists():   # (Room Survey's own environment, survey/README.md: CI and a fresh checkout have none)
    for f in sorted((ROOT / 'survey').glob('test_*.py')):
        add('survey_' + f.stem[5:], f'cd survey && ../.venv/bin/python -m unittest {f.stem}', ['survey/*.py', 'survey/presets/*.json'] + (['survey/*.js', 'survey/*.html', 'survey/ui.css'] if f.stem == 'test_companion' else []) + (['runner/nav/*.c', 'runner/nav/*.h'] if f.stem == 'test_live_map' else []), cost=22 if f.stem == 'test_survey' else 12 if f.stem == 'test_live_map' else 2)

node('test_page_loads', cost=9)
add('survey_replay_path', 'node tools/test_survey_replay_path.cjs')
for n in ('room_route mesh_contact hardware_wiring motor_wiring sensor_cal flow_cal compass_cal drone_attitude board_pinouts power_packs agent_hardware '
          'jobs own_jobs driver_presets flight_physics mixer fc_bench position_hold position_hold_pi gyro_spectrum starter_program ui_words drone_upload drone_arm drone_press drone_compare types sensor_models sensor_laws motor_laws power_laws power_monitors converters latches design_tokens daylight').split():
    node('test_' + n)
add('radios', 'node tools/test_radios.js', ['runner/link/*.[ch]', 'runner/pi/serial_baud.*'], cost=2)   # (it builds the link program's own reading of its settings)
for n, cost in (('fly_commands', 3), ('fly_to', 3), ('nav', 3), ('drone_follow', 3), ('space', 2), ('floor_match', 2), ('calibration', 2), ('board_install', 2)): node('test_' + n, cost=cost)
for i in range(1, 4): add(f'wheels_{i}', f'node tools/test_wheels.js {i}/3', cost=8)
for i in range(1, 10): add(f'rover_{i}', f'node tools/test_rover.js {i}/9', cost=12)   # (the shipped robot that drives, its program, and others like it)
for i in range(1, 19): add(f'strider_{i}', f'node tools/test_strider.js {i}/18', cost=14)   # (the shipped robot that balances on two wheeled legs)
for k in ('rover', 'quadx', 'ground'): add(f'rover_page_{k}', f'node tools/test_rover_page.js {k}', cost=12)
for i in range(1, 5): add(f'structure_{i}', f'node tools/test_structure.js {i}/4', cost=6)
node('test_materials', cost=3)
PARTS = 4
for i in range(1, PARTS + 1): add(f'flight_pi_{i}', f'node tools/test_flight_pi.js {i}/{PARTS}', cost=9)

TFLAGS = f'-pthread -O1 -Wall -Wextra -Werror {NOUNUSED} {UB} {FC}'
add('dfb_pi_warnings', f'${{CC:-cc}} {TFLAGS} -c runner/pi/dfb_pi.c -o $T/dfb_pi.o')
add('pi_control', 'python3 tools/test_pi_control.py', ['tools/test_pi_control.py', 'runner/pi/*.py'])

# the camera, the sensors
c('flow', 'runner/fc/test_flow.c runner/fc/flow_core.c', f'{UB} -Irunner/fc')
c('flow_in', 'runner/pi/test_flow_in.c runner/pi/flow_in.c', UB)
c('cam_live', 'runner/pi/test_cam_live.c', ASAN)
c('space_in', 'runner/pi/test_space_in.c runner/nav/near_core.c', f'{ASAN} {FC}')
c('near', 'runner/nav/test_near.c runner/nav/near_core.c', f'{ASAN} -Irunner/nav')
c('frame_out', 'runner/pi/test_frame_out.c runner/pi/frame_out.c', ASAN)
c('grey_jpeg', 'runner/pi/test_grey_jpeg.c runner/pi/grey_jpeg.c', ASAN)
c('gyro_zero', 'tools/test_gyro_zero.c', f'{UB} -Irunner/fc')
c('range_tof250', 'runner/pi/test_range_tof250.c', f'{ASAN} -Irunner/fc')
c('steady', 'runner/pi/test_steady.c', f'{ASAN} -pthread', args='$T')
c('steady_threads', 'runner/pi/test_steady.c', '-fsanitize=thread -pthread', args='$T')
if sys.platform.startswith('linux'): c('dfb_flow', 'runner/pi/test_dfb_flow.c runner/pi/frame_out.c runner/pi/grey_jpeg.c runner/fc/flow_core.c', f'{NOUNUSED} -Wno-unused-result -O1 -pthread -Irunner/fc')   # (V4L2: Linux's headers)
c('serial_tx', 'runner/pi/test_serial_tx.c runner/rn_link.c', f'{ASAN} -Irunner')
c('esp_sleep', 'runner/pi/test_esp_sleep.c runner/rn_link.c', f'{NOUNUSED} {ASAN} {FC}')
c('lab_keep', 'runner/pi/test_lab_keep.c runner/rn_link.c runner/rn.c', f'{NOUNUSED} -Wno-unused-function -DRT_OUT_CAP=32 {UB} {FC}', args='$T/lab_keep.dump')
c('accel_readout', 'tools/test_accel_readout.c', UB)
c('bus_gate', 'tools/test_bus_gate.c', UB)
c('sensor_drivers', 'tools/test_sensor_drivers.c', f'{UB} -Irunner/fc -Irunner', cost=2)

# the drone link (runner/link): its protocol, the radios, and all of it from the page's bridge to a stand-in dfb_pi
add('build_link', 'sh runner/link/build.sh', cost=3)
c('dlink', 'runner/link/test_dlink.c runner/link/dlink.c', f'{UB} -Irunner/link', opt='-O2', cost=15)
c('nrf24', 'runner/link/test_nrf24.c runner/link/nrf24.c', f'{ASAN} -Irunner/link')
c('mqtt', 'tools/test_mqtt_min.c runner/link/mqtt_min.c runner/rn_link.c', f'{ASAN} -Irunner/link -Irunner -Itools', cost=9)
for k, cost in (('wifi', 12), ('serial', 12), ('elrs', 15), ('espnow', 12), ('mqtt', 12), ('two', 12), ('map', 20), ('jobs', 20)):
    add('link_' + k, 'python3 tools/test_link.py ' + k, ['tools/test_link.py', 'tools/test_wifi_bridge.py', 'runner/link/*.[ch]', 'runner/ground/*.py'], after=['build_link'], cost=cost)
c('file_rx', 'runner/fc/test_file_rx.c runner/fc/file_rx.c runner/rn.c', f'{UB} {FC}')
c('escsniff', 'tools/test_escsniff.c runner/escsniff/main/sniff_core.c', f'{UB} -Irunner/escsniff/main')
for chip in ('ESP32', 'ESP32S3', 'ESP32C3'): c('motors_' + chip.lower(), 'tools/test_motor_outputs.c', f'{UB} -DCONFIG_IDF_TARGET_{chip}=1 -Itools/esp-stubs {FC}')

# the runtime: its programs, in JS and C, and through a real dfb_pi
node('test_rt_program', '$T', cost=2)
c('rt_flow', 'runner/fc/test_rt_flow.c', f'{ASAN} {FC}')
c('rt', 'runner/fc/test_rt.c ' + RT, f'{NOUNUSED} {ASAN} {FC}', '$T', after=['rt_program'], cost=2)
c('rt_pi', 'runner/fc/test_rt.c ' + RT, f'{NOUNUSED} {ASAN} -DRT_OUT_CAP=32 {FC}', '$T', after=['rt_program'], cost=2)
add('rt_lab', '${CC:-cc} -O2 -DRT_OUT_CAP=32 ' + FC + f' runner/pi/test_rt_lab.c {RT} runner/rn_link.c -lm -lutil -o $T/rt_lab.bin && $T/rt_lab.bin $T/rt_test.rnp runner/pi/dfb_pi',
    after=['rt_program', 'build_pi'], cost=30)
add('dfb_steady', '${CC:-cc} -Wall -Wextra -Werror ' + FC + ' runner/pi/test_dfb_steady.c runner/rn_link.c runner/rn.c -lm -lutil -o $T/dfb_steady.bin && $T/dfb_steady.bin runner/pi/dfb_pi',
    after=['build_pi'], cost=14)   # (a stalled UART, another program on its port: it goes on)
add('link_watch', '${CC:-cc} -Wall -Wextra -Werror ' + FC + ' runner/pi/test_link_watch.c runner/rn_link.c runner/rn.c -lm -lutil -o $T/link_watch.bin && $T/link_watch.bin runner/pi/dfb_pi',
    after=['build_pi'], cost=3)   # (a deaf port opened again)
# the person's own jobs: the core over a made-up link, and all of it from the page to a stand-in ESP32
add('build_jobs', 'sh runner/jobs/build.sh', cost=2)
add('jobs_run', 'node tools/test_jobs_run.js', ['tools/test_jobs_run.js', 'runner/jobs/*.[ch]', 'runner/rn*.[ch]'], cost=4)
add('jobs_drone', 'node tools/test_jobs_drone.js', ['tools/test_jobs_drone.js', 'tools/jobs_rig.py', 'runner/jobs/*', 'runner/pi/*.[ch]', 'runner/fc/*.[ch]', 'runner/rn*.[ch]', 'runner/ground/*.py'], after=['build_pi', 'build_jobs'], cost=14)
node('test_code_drivers', '$T')   # (drivers in code: leaves what they did on the bus for the C replay)
c('drv_core', 'tools/test_drv_core.c runner/fc/drv_core.c runner/rn.c', f'{ASAN} {FC}', '$T/drv_replay.txt', after=['code_drivers'])
node('test_motor_drivers', '$T/mot_replay.txt')   # (motors on a bus: leaves their traffic for the C replay)
c('mot_core', 'tools/test_mot_core.c runner/fc/mot_core.c runner/rn.c', f'{ASAN} {FC}', '$T/mot_replay.txt', after=['motor_drivers'])
# the whole flight firmware on a computer, on each chip: LiftLab's wiring and uploads, its tasks, the motors at its pins and buses
node('test_flight_fw', '$T/flight_fw.txt')
MAIN = 'runner/fc/esp32/main'
for kind, chip in (('esp32', 'esp32'), ('s3', 'esp32s3'), ('c3', 'esp32c3')):
    c('flight_fw_' + kind, f'tools/test_flight_fw.c {MAIN}/flight.c {MAIN}/outputs.c {MAIN}/config.c {MAIN}/drives.c {RT} runner/fc/drv_core.c runner/fc/mot_core.c runner/rn_link.c',
      f"{NOUNUSED} {ASAN} -pthread -DCONFIG_IDF_TARGET_{chip.upper()}=1 '-DCONFIG_IDF_TARGET=\"{chip}\"' -include tools/esp-stubs/freertos/FreeRTOS.h -Itools/esp-stubs {FC} -I{MAIN}",
      f'$T/flight_fw.txt {kind}', after=['flight_fw'], opt='-O1 -g', cost=8)
node('test_flight_log', '$T', after=['rt_lab'])   # (reads the log rt_lab got from a real dfb_pi)
node('test_telemetry_keep', '$T/lab_keep.dump', after=['lab_keep'])   # (decodes what the Pi's lab tap sent)
c('flight_log_pi', 'runner/pi/test_flight_log.c', f'{NOUNUSED} {ASAN} {FC}')

add('wifi_bridge', 'python3 tools/test_wifi_bridge.py', ['tools/test_wifi_bridge.py', 'runner/ground/*.py', 'defaults/site.json'], cost=2)
add('pi_suite', 'python3 tools/test_pi_suite.py', ['tools/test_pi_suite.py', 'runner/pi/suite/**', 'runner/pi/*.py', 'runner/ground/*.py', 'tools/*.sh'], cost=2)

# The page in Chrome: PAGE_S for all of them together, no more (the runner stops them there, and that is a failure). A new one has to
# fit in, or another goes. They run first and alone: beside the others pages load too late.
PAGES, PAGE_S = 3, 60
if not os.environ.get('CI'):
    for n, reads in (('look', ['index.html', 'fc-ide.html', 'css/**', 'js/*.js']),
                     ('view_buttons', ['js/view-buttons.js', 'js/view-settings.js', 'js/pilot.js', 'defaults/view-buttons.json']),
                     ('drone_takeover', ['js/drone-link.js', 'js/software.js', 'js/fc-lab-host.js']),
                     ('lab_send_saves', ['js/drone-link.js', 'js/drone-upload.js', 'js/fc-ide.js', 'js/fc-lab-host.js']),
                     ('control_keep', ['js/program-tuning.js', 'js/designs.js'])):
        add('browser_' + n, f'exec node tools/test_{n}.cjs', reads + [f'tools/test_{n}.cjs', 'tools/browser.cjs'], cost=9, page=True)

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
def scripts(f): return '\n'.join(re.findall(r'<script[^>]*src="([^"?]*)', (ROOT / f).read_text())).encode()   # (a page's list of them, without their stamps)
def digest(files):
    h = {}
    for f in files:
        try: h[f] = hashlib.sha1(scripts(f[:-8]) if f.endswith('#scripts') else (ROOT / f).read_bytes()).hexdigest()[:16]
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
    t0 = time.time(); page_end = t0 + PAGE_S; fails = []; done = {n: threading.Event() for n in run}; bad = set(); lock = threading.Lock()
    with tempfile.TemporaryDirectory(prefix='liftlab-tests-') as T:
        def one(t):
            n = t['name']; dep = [d for d in t['after'] if d in bad]
            if dep: return n, None, 0, f'not run: {dep[0]} failed'
            reads = Path(T) / f'{n}.reads'; before = globbed(t) | inside(c_reads(t['sh'])); sums = digest(before)
            env = {**os.environ, 'T': T, 'TEST_READS': str(reads), 'NODE_OPTIONS': f'--require {shlex.quote(str(ROOT / "tools/test_reads.cjs"))}', 'PYTHONDONTWRITEBYTECODE': '1'}
            s = time.time()
            try: p = subprocess.run(['bash', '-c', t['sh']], cwd=ROOT, env=env, capture_output=True, text=True, errors='replace', timeout=max(1, page_end - s) if t['page'] else 600); code, said = p.returncode, p.stdout + p.stderr
            except subprocess.TimeoutExpired: code, said = 1, f'the browser tests took more than their {PAGE_S} s together: make them quicker, or drop one' if t['page'] else 'took more than 10 minutes'
            took = time.time() - s
            seen = inside(reads.read_text().splitlines()) if reads.exists() and not t['page'] else set()   # (a page reads everything: what a browser test is about is in its list)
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
                    if not t['page'] and any(x['page'] for x in [*left, *going.values()]) or t['page'] and len(going) >= PAGES: continue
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
