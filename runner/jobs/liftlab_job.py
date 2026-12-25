"""A job's work done by a program of yours (docs/jobs.md): one function, called at each of the job's turns.

    from liftlab_job import run

    def work(st, s, knobs, dt):
        if s['near'] is None: return {'speed': None}      # None: the control stays as the person has it
        return {'speed': min(4, s['near']['nearest'])}

    run(work)

st: a dict that stays from turn to turn. s: what the job takes, by group (None while nothing of it is heard), and s['t'], the
seconds since it started. knobs: its settings. What it prints goes to the log, not to LiftLab. Python 3 alone, no packages.
"""
import json, os, sys


def run(work):
    out = os.fdopen(os.dup(1), 'w'); os.dup2(2, 1)      # (print() mustn't mix with the answers)
    st = {}
    for line in sys.stdin:
        s = json.loads(line); knobs, dt = s.pop('knobs'), s.pop('dt')
        out.write(json.dumps(work(st, s, knobs, dt)) + '\n'); out.flush()
