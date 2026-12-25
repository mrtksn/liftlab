"""An example of a job's work in Python (docs/jobs.md): the room ahead and to both sides, by the live map.
It takes near.free and gives ahead, left, right."""
from liftlab_job import run


def work(st, s, knobs, dt):
    if s['near'] is None or 'free' not in s['near']: return {}
    free = s['near']['free']                             # 16 directions, the first ahead, on to the left
    return {'ahead': free[0], 'left': free[4], 'right': free[12]}


run(work)
