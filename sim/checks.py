"""Tests every ability from random starts: weight, balance, motor strength, grip, senses and wind all change a little.

    python sim/checks.py                 every test, 20 tries each, sharing the work between processor cores
    python sim/checks.py keys climb      only these
    python sim/checks.py --tries 50      more tries
    python sim/checks.py climb --show 3  one try, printed step by step
Exit code 1 if a test does worse than its pass mark.
"""
import argparse
import math
import os
import sys
import time
from multiprocessing import Pool

import body  # first: it sets the paths
import numpy as np

import course as obstacles
import pilot
import show as routine
from pilot import D, S, TICK

STILL = (0, 0, 0, 0)
GUSTS = 1.0                                 # steady wind and size of its changes, in m/s. The strongest gusts then reach about 3 m/s
WINDY = ("hover", "tricks", "rush")
BAD = pilot.BAD

IN_THE_AIR = {m.capitalize() + "!" for m in [*pilot.TRICKS, "double flip", "loop", "dive"]} | {"Pull up!", "Going up", "Flying"}


class Try:
    """One attempt with one random robot."""

    def __init__(self, seed, gust=None, vary=1.0, show=False, name=""):
        rng = self.rng = np.random.default_rng(seed + 1000)
        a, gust = rng.uniform(0, 2 * math.pi), (GUSTS if name in WINDY else .5) if gust is None else gust
        self.r = body.Robot(body.Wind(gust * np.array([math.cos(a), math.sin(a), 0]), gust, seed=seed), seed, vary)
        self.show, self.why, self.seed = show, "", seed
        self.start()

    def start(self, x=0.0, y=40.0, yaw=None, box=False, **k):
        """On its wheels, on open floor far from the playground unless told otherwise."""
        self.r.reset(x=x, y=y, yaw=self.rng.uniform(-3, 3) if yaw is None else yaw, box=box, **k)
        self.p = pilot.Pilot(self.r)
        return self.run(.8 if not box else .3)

    def run(self, seconds, stick=STILL, until=None, watch=None):
        """Runs until the pilot reaches this mode. False if it does not get there in time, or falls."""
        self.p.stick[:] = stick
        for k in range(int(seconds / TICK)):
            seen = len(self.p.log)
            self.p.tick()
            if self.show and len(self.p.log) > seen:
                print(f"  {self.r.t:6.2f}  {self.p.note}   at {self.r.p.round(2)}")
            if watch:
                watch()
            if k % 10 == 0 and self.r.thrust.max() > 1.5 and self.r.gap()[0] < .008:
                self.why = f"a propeller hit its own {self.r.gap()[1]}"
                return False
            if self.r.leg_pose and self.r.bumped and self.p.mode in ("fly", "trick") + (("busy",) if self.p.note in IN_THE_AIR else ()):
                self.why = f"touched the floor with its {min(self.r.bumped)} during '{self.p.note}'"
                return False
            if self.p.note in BAD:
                self.why = self.p.note
                return False
            if until and self.p.mode == until and k > 3:
                return True
        self.why = self.why if until is None else f"never reached '{until}'"
        return until is None

    def ask(self, what, until, seconds=15):
        return self.p.ask(what) and self.run(seconds, until=until)

    def fly(self):
        return self.start(box=True) and self.ask("takeoff", "fly") and self.run(.5)


# Each test returns whether it worked, and one number worth knowing.
def stand(t):
    """Stands on two wheels for 60 s, shoved every 10 s, and stays within 60 cm of where it was before each shove"""
    r, ok, far = t.r, True, [0]
    for _ in range(6):
        a, home = t.rng.uniform(0, 2 * math.pi), r.p[:2].copy()
        r.shove[:] = 12 * math.cos(a), 12 * math.sin(a), 0
        ok = ok and t.run(.1)
        r.shove[:] = 0
        ok = ok and t.run(9.9, watch=lambda: far.append(np.linalg.norm(r.p[:2] - home)))
    return ok and max(far) < .6, 100 * max(far), "cm moved at most"


def keys(t):
    """Full stick in random directions, changing every second, like someone mashing the arrow keys"""
    ok, top = True, [0]
    for _ in range(12):
        f, w = t.rng.choice([-1, 0, 1], 2)
        ok = ok and t.run(1.0, (f, w, 0, 0), watch=lambda: top.append(abs(t.r.speed)))
    ok = ok and t.run(2)
    return ok and abs(t.r.speed) < .3, max(top), "m/s top speed"


def shows(t):
    """Spin and dance"""
    ok = True
    for m in t.rng.permutation(["spin", "dance"]):
        ok = ok and t.ask(str(m), "drive")
    return ok and t.run(.8), 2, "moves"


def flips(t):
    """Jump, front flip and backflip from the floor in random order, landing on its wheels each time"""
    ok, high = True, [0]
    for m in t.rng.permutation(["jump", "flip", "backflip"]):
        ok = ok and t.run(.6) and t.ask(str(m), "drive") and t.run(1.0)
    return ok, t.r.t, "s in all"


def leap(t):
    """Drives along the near platform, leaps over the 3 m gap and lands on the far one"""
    b, r = S.BLOCKS, t.r
    ok = t.start(x=b["near"][0] + .5, y=t.rng.uniform(-.3, .3), z=b["h"], yaw=t.rng.normal(0, .02))
    while ok and r.p[0] < b["near"][1] - 1.0:
        ok = t.run(.02, (1, 0, 0, 0))
    ok = ok and t.ask("leap", "drive") and t.run(.7)
    return ok and b["far"][0] < r.p[0] < b["far"][1] and r.p[2] > b["h"] + .2, r.p[0] - b["far"][0], "m past the gap"


def hover(t):
    """Flies as a box and holds its place within 25 cm for 8 s of wind"""
    ok, far = t.fly(), [0]
    home = t.p.goal.copy()
    ok = ok and t.run(8, watch=lambda: far.append(np.linalg.norm(t.r.p - home)))
    return ok and max(far) < .25, 100 * max(far), "cm away at most"


def tricks(t):
    """Four flips and rolls in random order, a corkscrew, a double flip and a loop, all in the air"""
    ok, low = t.fly(), [9]
    for m in [str(m) for m in t.rng.permutation(list(pilot.TRICKS))] + ["double flip", "loop"]:
        ok = ok and t.ask(m, "fly", 20) and t.run(.4, watch=lambda: low.append(t.r.p[2])) and t.r.z[2] > .9
    return ok, min(low), "m lowest"


def rush(t):
    """Flies fast in a random direction and goes straight into three random tricks, without calming down first"""
    ok, top = t.fly(), [0]
    for m in t.rng.choice([*pilot.TRICKS, "double flip", "loop", "dive"], 3, replace=False):
        stick = t.rng.uniform(-1, 1, 4) * (1, 1, .5, 1)
        ok = ok and t.run(1.2, stick, watch=lambda: top.append(float(np.linalg.norm(t.r.vel)))) and t.run(TICK) and t.ask(str(m), "fly", 20)
    return ok and t.run(1), max(top), "m/s before a trick"


def change(t):
    """From driving to flying and back to its wheels, twice"""
    ok = True
    for _ in range(2):
        f, w = t.rng.uniform(-1, 1, 2)
        ok = ok and t.run(1, (f, w, 0, 0)) and t.ask("takeoff", "fly") and t.run(1, (f, w, 0, w)) and t.run(.5) and t.ask("drive", "drive") and t.run(1)
    return ok, t.r.t, "s in all"


def climb(t):
    """Grabs the ladder, waves, climbs 8 rungs up and 4 down hand over hand, backflips off and flies"""
    r, L = t.r, S.LADDER
    ok = t.start(x=t.rng.uniform(-.5, 1), y=L["y"] + t.rng.uniform(-1, 1), box=True) and t.ask("takeoff", "fly")
    ok = ok and t.ask("climb", "climb", 25) and t.ask("wave", "climb")
    low = max(t.p.at_rung) if ok else 0
    ok = ok and rungs(t, 1, lambda: max(t.p.at_rung) >= low + 8) and rungs(t, -1, lambda: max(t.p.at_rung) <= low + 4)
    up = max(t.p.at_rung) - low if ok else 0
    ok = ok and t.ask("backflip", "fly") and t.run(1)
    return ok and r.p[2] > 1, up, "rungs above the start when it leaves"


def rungs(t, way, there):
    """Climbs until it is there."""
    begun = t.r.t
    while not there():
        if t.r.t > begun + 40:
            t.why = "climbed too slowly"
            return False
        if not t.run(.1, (0, 0, way, 0)):
            return False
    return t.run(4, until="climb")


def fine(t):
    """The climb once more, with the physics calculated in steps half as long, so the grip is not a trick of the simulator"""
    t.r.m.opt.timestep /= 2
    every, body.EVERY = body.EVERY, body.EVERY * 2
    try:
        return climb(t)
    finally:
        body.EVERY = every


def leave(t):
    """From the wheels into flight, onto the ladder, a few rungs up, lets go or backflips off, and a backflip onto its wheels"""
    L = S.LADDER
    ok = t.start(x=t.rng.uniform(-.5, 1), y=L["y"] + t.rng.uniform(-1, 1)) and t.ask("takeoff", "fly") and t.ask("climb", "climb", 25)
    top = max(t.p.at_rung) + int(t.rng.integers(0, 4)) if ok else 0
    ok = ok and rungs(t, 1, lambda: max(t.p.at_rung) >= top) and t.ask(str(t.rng.choice(["let go", "backflip"])), "fly") and t.ask("flip to wheels", "drive") and t.run(1.5)
    return ok, t.r.t, "s in all"


def whole(t):
    """The whole routine by itself, without a reset"""
    s = perform(t, 300)
    return s.done and not s.failed and not t.why, t.r.t, "s in all"


def perform(t, seconds):
    t.start(x=0, y=0, yaw=0)
    s = routine.Show(t.p)
    while not s.done and t.r.t < seconds and not t.why:
        s.tick()
        t.run(TICK, tuple(t.p.stick))
    t.why = t.why or s.failed
    return s


def takeover(t):
    """You grab the keys at a random moment of the routine. It finishes its move, obeys, and does not fall"""
    s = perform(t, t.rng.uniform(1, 185))
    at, stick = t.r.t, (*t.rng.uniform(-1, 1, 2), 0, t.rng.uniform(-1, 1))
    ok = not t.why
    while ok and t.p.mode not in routine.READY and t.r.t < at + 25:
        ok = t.run(TICK)
    if t.p.mode == "climb":
        stick = 0, 0, 1, 0
    elif t.p.mode == "drive" and t.r.p[2] > .7:                # on a platform: only turn, or the random keys drive it off the edge
        stick = 0, stick[1], 0, 0
    ok = ok and t.p.mode in routine.READY and t.run(1.5, stick) and t.run(3)
    return ok and t.p.mode in routine.READY, at, "s into the routine"


def combos(t):
    """Flip over the gap, jet drive, corkscrew, dive, and a backflip straight onto its wheels"""
    b, r = S.BLOCKS, t.r
    ok = t.start(x=b["near"][0] + .5, y=t.rng.uniform(-.3, .3), z=b["h"], yaw=t.rng.normal(0, .02))
    while ok and r.p[0] < b["near"][1] - 1.0:
        ok = t.run(.02, (1, 0, 0, 0))
    ok = ok and t.ask("flip leap", "drive") and t.run(.7) and b["far"][0] < r.p[0] < b["far"][1] and r.p[2] > b["h"] + .2
    t.why = t.why or ("" if ok else "missed the platform")
    ok = ok and t.start() and t.run(1, (1, 0, 0, 0))
    top = [0]
    ok = ok and t.p.ask("boost") and t.run(6, until="drive", watch=lambda: top.append(r.speed)) and t.run(1)
    ok = ok and t.ask("takeoff", "fly") and t.ask("corkscrew", "fly") and t.ask("dive", "fly") and t.ask("flip to wheels", "drive") and t.run(1)
    return ok, max(top), "m/s jet drive"


def course(t):
    """The whole obstacle course in one go, without touching an obstacle or going round one"""
    obstacles.use()
    try:
        t = Try(t.seed, show=t.show, name="course")
        t.r.reset()
        t.p = pilot.Pilot(t.r)
        c = obstacles.Course(t.p)
        while not c.done and t.r.t < 200:
            c.tick()
            seen = len(t.p.log)
            t.p.tick()
            if t.show and len(t.p.log) > seen:
                print(f"  {t.r.t:6.2f}  {obstacles.PARTS[c.at]:28} {t.p.note}   at {t.r.p.round(2)}")
    finally:
        obstacles.leave()
    return c.done and not c.failed, t.r.t, "s", f"{c.failed} at '{obstacles.PARTS[c.at]}'" if c.failed else ""


def heavy(t):
    """MUST FAIL: jumping into flight and staying up with twice the weight"""
    m = t.r.m
    m.body_mass[:] *= 2
    m.body_inertia[:] *= 2
    body.mujoco.mj_setConst(m, t.r.d)
    ok = t.start() and t.ask("takeoff", "fly", 6) and t.run(2)
    return ok and t.r.p[2] > 1, t.r.p[2], "m high"


def weak(t):
    """MUST FAIL: hanging on the ladder with claw motors 40 times weaker"""
    r, L = t.r, S.LADDER
    ok = t.start(x=1.0, y=L["y"], box=True) and t.ask("takeoff", "fly")
    for n in r.act:
        if n.endswith(("_front", "_rear")):
            r.m.actuator_ctrlrange[r.act[n]] = -.1, .1
    ok = ok and t.ask("climb", "climb", 25) and t.run(2)
    return ok, max(r.claw_load), "N on a claw"


TESTS = dict(stand=(stand, .96), keys=(keys, .9), shows=(shows, .95), flips=(flips, .9), leap=(leap, .9), hover=(hover, .96), tricks=(tricks, .96), rush=(rush, .96),
             change=(change, .9), climb=(climb, .9), fine=(fine, .9), leave=(leave, .9), combos=(combos, .9), course=(course, .9),
             whole=(whole, .8), takeover=(takeover, .8), heavy=(heavy, None), weak=(weak, None))


def one(job):
    name, seed, show = job
    t = Try(seed, show=show, name=name)
    try:
        ok, number, unit, *why = TESTS[name][0](t)
        t.why = why[0] if why else t.why
    except Exception as e:                                  # a crash is one lost try, not the end of the run
        if show:
            raise
        ok, number, unit, t.why = False, float("nan"), "", f"crashed, {type(e).__name__}: {e}"
    return name, seed, bool(ok), float(number), unit, t.why


def main():
    a = argparse.ArgumentParser()
    a.add_argument("tests", nargs="*", default=[])
    a.add_argument("--tries", type=int, default=20)
    a.add_argument("--show", type=int)
    a.add_argument("--cores", type=int, default=max(1, min(4, (os.cpu_count() or 2) - 2)))
    a = a.parse_args()
    names = a.tests or list(TESTS)
    if a.show is not None:
        for n in names:
            print(n, one((n, a.show, True))[2:])
        return
    begun = time.time()
    jobs = [(n, s, False) for n in names for s in range(a.tries if TESTS[n][1] else 5)]
    bad = 0
    with Pool(a.cores) as pool:
        for n, r in finished(pool.imap_unordered(one, jobs), names, jobs):
            bad += not report(n, r)
    print(f"{'all passed' if not bad else str(bad) + ' failed'} in {time.time() - begun:.0f} s")
    sys.exit(bad > 0)


def finished(results, names, jobs):
    """Hands over each test as soon as its last try is done."""
    have, size = {n: [] for n in names}, {n: sum(j[0] == n for j in jobs) for n in names}
    for q in results:
        have[q[0]].append(q)
        if len(have[q[0]]) == size[q[0]]:
            yield q[0], sorted(have[q[0]])


def report(n, r):
    won, need = sum(q[2] for q in r), TESTS[n][1]
    good = won >= need * len(r) - 1e-9 if need else won == 0
    nums = [q[3] for q in r if q[3] == q[3]] or [0]
    print(f"{'ok  ' if good else 'FAIL'} {n:7} {won:3} of {len(r)}   {TESTS[n][0].__doc__}   [{np.median(nums):.2f} usually, {min(nums):.2f} to {max(nums):.2f} {r[0][4]}]", flush=True)
    lost = [f"{q[1]}{': ' + q[5] if q[5] else ''}" for q in r if not q[2]]
    if lost and need:
        print("       lost:", ", ".join(lost), flush=True)
    return good


if __name__ == "__main__":
    main()
