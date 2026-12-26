"""The cut of the film: which part of the run each shot shows, how fast, and where the camera is."""
import math

import numpy as np

FPS = 30


def ease(f):
    f = min(1.0, max(0.0, f))
    return f * f * (3 - 2 * f)


class Shot:
    """`pace`: speed at moments of the run, 1 is real time. `eye` and `aim` go from their first to their second place."""

    def __init__(self, name, t0, t1, pace, eye, aim, lens, stop=2.8, follow=None, soft=.22, spin=0.0, still=0.0, roll=(0, 0)):
        self.name, self.eye, self.aim, self.lens, self.stop, self.follow, self.soft, self.spin, self.roll = name, eye, aim, lens, stop, follow, soft, spin, roll
        self.t = [t0]
        if still:                                               # the robot stands, only the camera moves
            self.t = np.linspace(t0, t1, round(still * FPS) + 1).tolist()
        while self.t[-1] < t1 and not still:
            p = pace if isinstance(pace, (int, float)) else float(np.interp(self.t[-1], *zip(*pace)))
            self.t.append(self.t[-1] + p / FPS)
        self.n = len(self.t) - 1

    def ready(self, run):
        self.run = run
        return self

    def time(self, n):
        if n < 0:
            return max(0.0, self.t[0] + n * (self.t[1] - self.t[0]))
        return self.t[n] if n < len(self.t) else self.t[-1]

    def robot(self, t, soft):
        """Where the robot is, smoothed so that the camera does not shake."""
        T, c = self.run["t"], self.run["com"]
        when = np.clip(t + np.linspace(-2, 2, 9) * soft, 0, T[-1])
        k = np.exp(-np.linspace(-2, 2, 9) ** 2 / 2)
        return np.array([(np.interp(when, T, c[:, i]) * k).sum() / k.sum() for i in range(3)])

    def view(self, n):
        t, f = self.time(n), ease((n + .5) / self.n)
        p = self.robot(t, self.soft)
        mix = lambda ab: np.array(ab[0], float) * (1 - f) + np.array(ab[1], float) * f
        eye, aim = mix(self.eye), mix(self.aim)
        if self.spin:                                           # round the robot, in degrees over the shot
            q = math.radians(self.spin) * f
            eye = np.array([eye[0] * math.cos(q) - eye[1] * math.sin(q), eye[0] * math.sin(q) + eye[1] * math.cos(q), eye[2]])
        if self.follow is not None:                             # how much the camera travels along: x, y, z
            eye = eye + p * self.follow
        eye[2] = max(eye[2], .10)
        lens = self.lens if isinstance(self.lens, (int, float)) else float(mix(self.lens))
        return dict(eye=eye, aim=aim + p, lens=lens, stop=self.stop, roll=float(mix(self.roll)))


def film(run, d):
    note = lambda name, k=0: [n[0] for n in d["notes"] if n[1] == name][k]
    step = lambda i: float(run["t"][np.argmax(run["step"] >= i)])
    crossed = lambda x: float(run["t"][np.argmax(run["com"][:, 0] >= x)])
    P, end = d["places"], d["end"]
    flip, jump, leap, jet, up = note("Front flip!"), note("Jump!"), note("Leap!"), note("Jet drive!"), note("Up and away!")
    reach, got, climb, wave, off = note("Reaching out"), note("Got it!"), note("Climbing"), note("Hello!"), note("Backflip off the ladder!")
    cork, dive, pull, loop, double, land = note("Corkscrew!"), note("Dive!"), note("Pull up!"), note("Loop!"), note("Double flip!"), note("Backflip onto its wheels!")
    limbo, door, slot, bridge = crossed(P["limbo"]), crossed(P["door"]), crossed(P["slot"]), crossed(P["bridge"])
    spin, dance = note("Spin!"), note("Dance")
    lava = d["lava"]
    go, xy = (1, 1, 1), (1, 1, .35)
    ladder = float(run["com"][int(np.searchsorted(run["t"], wave))][0]) + .19
    X = lambda x, y, z: (x, y, z)
    cut = [
        Shot("over the city", 0, .02, 1, (X(-13, -13, 9.5), X(-3.4, -3.6, 1.0)), (X(26, 9, 1.5), X(1.2, .5, .1)), (22, 30), 8, still=5.0),
        Shot("face", .02, .35, 1, (X(1.25, -.95, .02), X(.95, -.55, .20)), (X(0, 0, .18), X(0, 0, .20)), (42, 50), 1.6, follow=go, still=2.6),
        Shot("slalom, from the front", 1.0, 5.3, 1.35, (X(2.9, -.9, -.18), X(2.4, .9, -.12)), (X(0, 0, .05), X(0, 0, .05)), 32, 2.2, follow=(1, 0, 1), soft=.35),
        Shot("slalom, from behind", 5.3, step(1) - .2, 1.6, (X(-2.0, -1.5, 1.5), X(-1.9, -1.5, .5)), (X(.9, 0, 0), X(.8, 0, .1)), 28, 3.2, follow=(1, .3, 1), soft=.35),
        Shot("limbo", limbo - 1.0, limbo + .75, [(limbo - 1, 1), (limbo - .35, .45), (limbo + .3, .45), (limbo + .7, 1)], (X(P["limbo"] + 1.7, -1.7, .42), X(P["limbo"] + 1.9, -1.35, .36)), (X(.2, 0, .14), X(.1, 0, .12)), 30, 2.4),
        Shot("front flip", flip - .25, flip + 1.75, [(flip, 1), (flip + .35, .36), (flip + 1.15, .36), (flip + 1.5, .9)], (X(.9, -2.9, -.15), X(.5, -2.7, -.3)), (X(.1, 0, .05), X(0, 0, 0)), 33, 2.2, follow=(1, 1, .6)),
        Shot("jump", jump - .1, jump + 1.55, [(jump, 1), (jump + .4, .55), (jump + 1.0, .55), (jump + 1.4, 1)], (X(2.3, -1.9, .30), X(1.8, -2.0, .22)), (X(0, 0, .02), X(0, 0, .02)), 32, 2.4, follow=xy),
        Shot("leap", leap - .15, leap + 2.45, [(leap + .2, 1), (leap + .5, .42), (leap + 1.7, .42), (leap + 2.2, .9)], (X(lava[0] + .6, -3.0, 1.35), X(lava[1] + 1.0, -3.0, 1.55)), (X(0, 0, -.35), X(0, 0, -.25)), (22, 26), 3.5),
        Shot("jet drive, launch", jet - .1, jet + 1.5, [(jet, 1), (jet + .6, .7), (jet + 1.5, .9)], (X(-2.3, -1.0, .0), X(-1.7, -.8, -.22)), (X(1.0, 0, .1), X(1.4, 0, .1)), (28, 20), 3.2, follow=go, soft=.10),
        Shot("jet drive, beside it", jet + 1.5, jet + 3.0, 1.0, (X(-.5, -1.55, -.12), X(.9, -1.45, -.16)), (X(.25, 0, .10), X(.1, 0, .12)), (22, 20), 3.2, follow=(1, 0, 1), soft=.10),
        Shot("jet drive, from the front", jet + 3.0, jet + 4.0, 1.0, (X(2.6, .75, -.22), X(1.9, .55, -.25)), (X(0, 0, .12), X(0, 0, .14)), (24, 22), 3.0, follow=(1, 0, 1), soft=.10),
        Shot("jet drive, flying by", jet + 4.0, door - .45, 1.0, (X(d["jet"] + 22.6, -1.62, .24), X(d["jet"] + 22.8, -1.62, .24)), (X(0, 0, .08), X(0, 0, .08)), (24, 24), 3.5, soft=.05),
        Shot("the door", door - .45, door + .55, [(door - .45, .8), (door - .2, .36), (door + .25, .36), (door + .6, .9)], (X(P["door"] + 4.2, -.95, .22), X(P["door"] + 4.0, -.75, .26)), (X(.0, 0, .1), X(0, 0, .05)), (38, 26), 2.8),
        Shot("take-off", up - .05, up + 2.0, [(up + .2, .8), (up + .45, .42), (up + 1.2, .5), (up + 2, 1)], (X(1.9, -2.3, -.05), X(1.7, -2.2, -.15)), (X(0, 0, .05), X(0, 0, 0)), 32, 2.2, follow=(1, 1, .55), spin=-38),
        Shot("letterbox", slot - 1.0, slot + 1.05, [(slot - 1, 1), (slot - .4, .55), (slot + .5, .55), (slot + 1, 1)], (X(P["slot"] + 3.0, -1.2, 1.55), X(P["slot"] + 2.5, -1.0, 1.8)), (X(0, 0, 0), X(0, 0, 0)), 34, 2.4),
        Shot("grabbing the ladder", got - 2.6, got + .4, 1.5, (X(ladder + .95, -1.35, 1.35), X(ladder + .75, -1.2, 1.55)), (X(.25, 0, .10), X(.25, 0, .12)), 34, 2.4),
        Shot("climbing", climb + .3, wave - .3, 3.2, (X(ladder - 1.5, -1.5, .35), X(ladder - 1.4, -1.25, .9)), (X(.1, 0, .15), X(.1, 0, .15)), 30, 3.0),
        Shot("hello", wave + .3, wave + 2.9, 1.0, (X(-.35, -1.75, .30), X(.05, -1.55, .36)), (X(.0, 0, .20), X(.0, 0, .22)), 36, 2.0, follow=go),
        Shot("backflip off the ladder", off + .45, off + 3.25, [(off + .5, 1), (off + .8, .42), (off + 3.0, .5), (off + 3.3, 1)], (X(ladder - 1.0, -3.6, 1.0), X(ladder - 3.2, -3.1, 1.7)), (X(.25, 0, .05), X(0, 0, 0)), 33, 2.6),
        Shot("corkscrew, behind", cork + .1, cork + 1.75, [(cork, 1), (cork + .8, .65)], (X(-2.7, -1.3, .3), X(-2.4, -1.0, -.5)), (X(1.2, 0, .3), X(1.6, 0, .5)), (28, 22), 4.0, follow=go, soft=.13),
        Shot("corkscrew, in front", cork + 1.75, cork + 3.9, [(cork + 1.7, .5), (cork + 3.2, .5), (cork + 3.9, 1)], (X(d["rings"][2][0] + 2.7, -2.0, 6.3), X(d["rings"][2][0] + 2.3, -2.2, 4.9)), (X(0, 0, 0), X(0, 0, 0)), (32, 30), 3.0),
        Shot("dive", dive + .05, pull + .95, [(dive, .9), (dive + .4, .5), (pull + .9, .5)], (X(P["bridge"] - .6, -2.4, .5), X(P["bridge"] - .8, -2.2, .7)), (X(0, 0, 0), X(0, 0, 0)), (62, 24), 3.5, soft=.10),
        Shot("bridge", bridge - .42, bridge + .85, [(bridge - .4, .42), (bridge + .3, .42), (bridge + .8, 1)], (X(P["bridge"] + 4.6, -1.3, .55), X(P["bridge"] + 4.3, -1.6, .75)), (X(0, 0, .1), X(0, 0, .05)), (34, 26), 3.0),
        Shot("loop", loop + .1, loop + 3.3, [(loop, .9), (loop + .9, .62), (loop + 2.8, .62), (loop + 3.2, 1)], (X(P["loop"] - 5.4, -5.0, 1.0), X(P["loop"] - 3.2, -5.6, 1.5)), (X(.0, 0, .1), X(0, 0, .1)), 35, 4.0),
        Shot("double flip", double + .05, double + 2.7, [(double, 1), (double + .5, .45), (double + 1.8, .45), (double + 2.6, .9)], (X(P["arm"] - 3.2, -3.2, 2.3), X(P["arm"] - 3.4, -2.6, 2.6)), (X(.2, .1, -.5), X(.2, .1, -.45)), 30, 4.0),
        Shot("onto the podium", land + .05, step(14) + .05, [(land, 1), (land + .4, .45), (land + 1.5, .5), (land + 2, 1.5), (land + 4, 2.2), (step(14), 1.6)], (X(end + 1.4, -4.3, 2.5), X(end + 1.9, -2.6, .95)), (X(0, 0, -.55), X(0, 0, .05)), (26, 30), 3.0),
        Shot("spin", step(14) + .1, spin + 2.6, 1.0, (X(end + 1.8, -2.3, .62), X(end + 1.8, -1.3, .75)), (X(0, 0, .15), X(0, 0, .15)), 32, 2.0),
        Shot("dance", dance + .2, dance + 6.4, 1.0, (X(end - .7, -2.6, .75), X(end - 3.6, -4.3, 2.1)), (X(0, 0, .12), X(.3, .2, .3)), (34, 35), 3.5),
    ]
    return [s.ready(run) for s in cut]
