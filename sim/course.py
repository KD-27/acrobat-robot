"""The obstacle course: every obstacle needs another ability, and none comes twice.

    python sim/play.py --course --show      watch it run the course
    python sim/play.py --course             try it yourself

It uses the same stick and the same moves as you do in the game. Touching an obstacle counts as failing, and so does
going round one. Two obstacles move: a door that shuts, and an arm that sweeps past.
"""
import math

import numpy as np

import build_scene as S
import design as D
import pilot
from body import clip, limit, wrap
from pilot import BAD, TICK

READY = ("fly", "drive", "climb")

# ---- where everything stands (m). It runs along x
POLES, WEAVE = (3.0, 5.5, 8.0, 10.5), .76           # slalom, and how far it swings out
LIMBO = (14.0, .79)                                 # x, and height of the bar's underside
WALL = (18.0, .10, .50)                             # x, thickness, height
STEP, GAP, HIGH = 21.8, 3.0, .25                    # first platform's edge, the lava between the two, their height
ONE, TWO = (STEP, STEP + 5.6), (STEP + 5.6 + GAP, STEP + 10.4 + GAP)
JET = TWO[1] + 4.5                                  # where the jet drive starts
DOOR = JET + 28.0
SLOT = (JET + 48.0, 1.70, .62, 1.30)                # x, middle, height and width of the opening
LADDER = SLOT[0] + 8.0
CORK = LADDER - 1.4                                 # where the corkscrew starts
RINGS = [(3.4, 0, 4.83, 42), (6.8, -.23, 7.66, 0), (9.6, -.28, 6.16, -40)]      # from there: x, y, z, and which way each ring points
RING = 1.00                                         # inner radius
DIVE = CORK + 13.0
BRIDGE = (DIVE + 4.2, 1.95)                         # x, underside
LOOP = DIVE + 9.0
BAR = (LOOP + 2.95, 3.10)                           # x, height of the bar it loops round
SWEEP = LOOP + 9.0
ARM = 2.70                                          # height of the sweeping arm
END = SWEEP + 4.5
PODIUM = .30
DOOR_AT, DOOR_SPEED = 2.95, .33                     # height it hangs at (m), and how fast it comes down (m/s)
STRAIGHT = (4.0, 20.0, 2.5)                         # steering in the jet drive: how hard, how far ahead it looks (m), and how much it damps its turning
ARM_TURN = 1.9                                      # s, for its one turn


def box(name, x, y, z, a, b, c, colour, more=""):
    return f'<geom name="{name}" type="box" pos="{x:.3f} {y:.3f} {z:.3f}" size="{a / 2:.3f} {b / 2:.3f} {c / 2:.3f}" material="{colour}" class="ground" {more}/>'


def rod(name, a, b, size, colour):
    return f'<geom name="{name}" type="capsule" size="{size}" fromto="{" ".join(f"{v:.3f}" for v in (*a, *b))}" material="{colour}" class="ground"/>'


def paint(x, y, a, b, colour, z=.001):
    return f'<geom {S.LOOK} type="box" pos="{x:.3f} {y} {z}" size="{a / 2:.3f} {b / 2} .001" material="{colour}"/>'


def scene():
    a, b = -1.5, END + 3.2                              # the track, with a cross line in front of every obstacle
    out = [paint((a + b) / 2, 0, b - a, 3.6, "track", .0005)] + [paint((a + b) / 2, s * 1.76, b - a, .08, "white", .001) for s in (-1, 1)]
    out += [paint(x, 0, .10, 3.44, "ramp", .001) for x in (0, 1.2, LIMBO[0] - 1.7, WALL[0] - 1.6, STEP - 1.3, JET, SLOT[0] - 2.2, LADDER - 1.2, BRIDGE[0] - 1.5, LOOP, SWEEP - 1.5, END - 2.2)]
    for i, x in enumerate(POLES):
        out += [rod(f"slalom_{i}", (x, 0, 0), (x, 0, 1.3), .025, "orange"), f'<geom {S.LOOK} type="cylinder" pos="{x} 0 .008" size=".13 .008" material="hub"/>']
    x, z = LIMBO
    out += [rod("limbo_bar", (x, -1, z + .02), (x, 1, z + .02), .02, "orange")] + [box(f"limbo_{s}", x, s * 1.0, .6, .08, .08, 1.2, "wall") for s in (-1, 1)]
    x, t, h = WALL
    out += [box("wall_0", x, 0, h / 2, t, 2.2, h, "wall"), box("wall_1", x, 0, h - .02, t + .01, 2.22, .06, "orange")]
    for a, b in (ONE, TWO):
        out += [box(f"floor_{a:.0f}", (a + b) / 2, 0, HIGH / 2, b - a, 2.6, HIGH, "step"), *(paint(v, 0, .08, 2.6, "ramp", HIGH + .001) for v in (a + .04, b - .04))]
    out.append(paint(ONE[1] + GAP / 2, 0, GAP, 2.6, "lava", .004))
    # the door hangs in its frame, and a script lets it down
    out += [box(f"door_{s}", DOOR, s * .93, 2.3, .14, .14, 4.6, "wall") for s in (-1, 1)] + [box("door_2", DOOR, 0, 4.6, .14, 2.0, .14, "wall")]
    out.append(f'<body name="door" mocap="true" pos="{DOOR} 0 {DOOR_AT}">' + box("door_3", 0, 0, 1.1, .06, 1.70, 2.2, "step") + "".join(box(f"door_{4 + i}", 0, 0, .12 + .5 * i, .07, 1.70, .08, "orange") for i in range(4)) + "</body>")
    x, z, h, w = SLOT
    lo, hi, top, wide = z - h / 2, z + h / 2, 3.0, 3.0
    out += [box("slot_0", x, 0, lo / 2, .12, wide, lo, "wall"), box("slot_1", x, 0, (hi + top) / 2, .12, wide, top - hi, "wall")]
    out += [box(f"slot_{2 + i}", x, s * (w + wide) / 4, z, .12, (wide - w) / 2, h, "wall") for i, s in enumerate((-1, 1))]
    out += [box(f"slot_{4 + i}", x, 0, v, .14, w, .04, "orange") for i, v in enumerate((lo - .02, hi + .02))]
    out.append(S.ladder())
    for i, (dx, y, z, tilt) in enumerate(RINGS):
        c, a = np.array([CORK + dx, y, z]), math.radians(tilt)
        up = np.array([-math.sin(a), 0, math.cos(a)])
        at = [c + (RING + .04) * (math.cos(q) * up + math.sin(q) * np.array([0, 1, 0])) for q in np.linspace(0, 2 * math.pi, 25)]
        out += [rod(f"rings_{i}_{k}", p, q, .04, "orange") for k, (p, q) in enumerate(zip(at, at[1:]))]
        out.append(rod(f"rings_{i}_post", (*at[12][:2], 0), at[12], .035, "wall"))
    x, z = BRIDGE
    out += [box("bridge_0", x, 0, z + .9, .5, 4.0, 1.8, "wall"), box("bridge_1", x, 0, z + .03, .52, 4.02, .06, "orange")] + [box(f"bridge_{2 + i}", x, s * 1.85, z / 2, .5, .3, z, "wall") for i, s in enumerate((-1, 1))]
    x, z = BAR
    out += [rod("loop_0", (x, -1.5, z), (x, 1.5, z), .06, "orange")] + [box(f"loop_{1 + i}", x, s * 1.5, z / 2 + .1, .14, .14, z + .2, "wall") for i, s in enumerate((-1, 1))]
    out += [f'<geom name="arm_0" type="cylinder" pos="{SWEEP} 2 {ARM / 2}" size=".09 {ARM / 2}" material="wall" class="ground"/>']
    out.append(f'<body name="arm" mocap="true" pos="{SWEEP} 2 {ARM}" euler="0 0 90"><geom name="arm_1" type="cylinder" size=".14 .10" material="wall" class="ground"/>' + rod("arm_2", (.1, 0, 0), (3.0, 0, 0), .06, "orange") + "</body>")
    out += [box("podium", END, 0, PODIUM / 2, 2.8, 2.8, PODIUM, "step"), paint(END, 0, 1.5, 1.5, "ramp", PODIUM + .001), paint(END, 0, 1.36, 1.36, "hub", PODIUM + .002)]
    x = END + 2.2                                       # the finish, with a chequered banner
    out += [box(f"finish_{s}", x, s * 1.7, 1.6, .12, .12, 3.2, "wall") for s in (-1, 1)]
    out += [box(f"finish_{i}_{k}", x, -1.5 + .3 * i, 2.75 + .3 * k, .05, .3, .3, "white" if (i + k) % 2 else "dark") for i in range(11) for k in range(3)]
    return "".join(out)


PLAYGROUND = S.scenery, dict(S.LADDER), list(S.FLOORS)


def leave():
    """Back to the playground."""
    S.scenery = PLAYGROUND[0]
    S.LADDER.update(PLAYGROUND[1])
    S.FLOORS[:] = PLAYGROUND[2]


def use():
    """From now on, robots stand on the course instead of in the playground."""
    S.scenery = scene
    S.LADDER.update(x=LADDER, y=0.0)
    S.FLOORS[:] = [(*ONE, -1.3, 1.3, HIGH), (*TWO, -1.3, 1.3, HIGH), (END - 1.4, END + 1.4, -1.4, 1.4, PODIUM)]


PARTS = ["Slalom", "Limbo", "Front flip over the wall", "Jump up", "Leap over the lava", "Race the closing door", "Through the letterbox", "Climb the ladder", "Backflip off the ladder",
         "Corkscrew through the rings", "Dive under the bridge", "Loop round the bar", "Double flip over the arm", "Backflip onto the podium", "Finish!"]
PLACES = dict(slalom=POLES[-1], limbo=LIMBO[0], wall=WALL[0], door=DOOR, slot=SLOT[0], rings=CORK + RINGS[-1][0] + .4, bridge=BRIDGE[0], loop=BAR[0] + 1.6, arm=SWEEP + .9)


def solids(m):
    """The obstacles it must not touch: number of the shape, and its name."""
    return {g: m.geom(g).name for g in range(m.ngeom) if m.geom(g).name.split("_")[0] in PLACES}


def colour(m, x, begin=False):
    """Everything orange on an obstacle turns green once it is behind the robot."""
    orange, green = m.material("orange").id, m.material("done").id
    for g, name in solids(m).items():
        if m.geom_matid[g] == orange and x > PLACES[name.split("_")[0]] + .5:
            m.geom_matid[g] = green
        elif begin and m.geom_matid[g] == green:
            m.geom_matid[g] = orange


class Course:
    """Runs the course. `tick` before every tick of the pilot, just as with a show. When you steer yourself, only `move` is used."""

    def __init__(self, p):
        self.p, self.r, self.at, self.done, self.failed = p, p.r, 0, False, ""
        m = self.r.m
        self.solid = solids(m)
        self.slab = m.geom("floor").id
        self.door, self.arm = (m.body(n).mocapid[0] for n in ("door", "arm"))
        self.shut = self.swung = None                       # when the door and the arm started
        self.times, self.was = [], self.r.p.copy()
        self.now = self.run()
        self.move()

    # ---- the moving obstacles
    def move(self):
        d, t, x, z = self.r.d, self.r.t, self.r.p[0], DOOR_AT
        if self.shut is None and self.p.note == "Jet drive!" and TWO[1] < x < DOOR:
            self.shut = t
        if self.swung is None and self.p.note == "Double flip!" and abs(x - SWEEP) < 1.5:
            self.swung = t
        if self.shut is not None:
            z = max(.0, DOOR_AT - DOOR_SPEED * (t - self.shut))
        d.mocap_pos[self.door] = DOOR, 0, z
        q = 0 if self.swung is None else pilot.ease(0, 2 * math.pi, (t - self.swung) / ARM_TURN)
        d.mocap_pos[self.arm] = SWEEP, 2, ARM
        d.mocap_quat[self.arm] = math.cos((q + math.pi / 2) / 2), 0, 0, math.sin((q + math.pi / 2) / 2)

    def judge(self):
        d, p, was = self.r.d, self.r.p, self.was
        for c in d.contact:
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.solid and b in self.r.mine:
                    return f"touched the {self.solid[a]} with its {self.r.m.body(self.r.m.geom_bodyid[b]).name}"
                if a == self.slab and b in self.r.mine and ONE[1] < p[0] < TWO[0]:
                    return "touched the lava"
        crossed = lambda x: was[0] < x <= p[0]
        if any(crossed(x) and p[1] * (1 if i % 2 else -1) < .1 for i, x in enumerate(POLES)):
            return "went round the wrong side of a pole"
        if crossed(LIMBO[0]) and p[2] > LIMBO[1] or crossed(WALL[0]) and p[2] < WALL[2] or crossed(DOOR) and (abs(p[1]) > .8 or p[2] > 2):
            return "went round an obstacle"
        if crossed(SLOT[0]) and (abs(p[1]) > SLOT[3] / 2 or abs(p[2] - SLOT[1]) > SLOT[2] / 2) or crossed(BRIDGE[0]) and p[2] > BRIDGE[1]:
            return "went round an obstacle"
        for dx, y, z, tilt in RINGS:
            c, n = np.array([CORK + dx, y, z]), np.array([math.cos(math.radians(tilt)), 0, math.sin(math.radians(tilt))])
            if (was - c) @ n < 0 <= (p - c) @ n and abs(p[0] - c[0]) < 1.6 and np.linalg.norm(p - c) > RING and self.p.mode == "trick":
                return f"missed a ring by {np.linalg.norm(p - c) - RING:.2f} m"
        self.was = p.copy()
        return ""

    def tick(self):
        if self.done:
            return
        self.move()
        wrong = self.p.note if self.p.note in BAD else self.judge()
        if wrong:
            self.failed, self.done = wrong, True
        try:
            next(self.now)
        except StopIteration:
            self.done = True
        if self.done:
            self.p.stick[:] = 0

    # ---- what it can do with the stick
    def part(self):
        self.times.append(round(self.r.t, 2))
        self.at += 1

    def give_up(self, why):
        self.failed, self.done = why, True
        yield

    def drive(self, x, speed, path=lambda x: 0.0, duck=0.0, look=.9):
        """Rolls along a path until this x."""
        r, t0 = self.r, self.r.t
        while r.p[0] < x:
            want = math.atan2(path(r.p[0] + look) - r.p[1], look)
            self.p.stick[:] = speed / pilot.DRIVE_SPEED, clip(1.3 * wrap(want - r.heading), -1, 1), duck, 0
            if r.t > t0 + 25:
                yield from self.give_up("never got to the next obstacle")
            yield

    def wait(self, seconds, *stick):
        t0 = self.r.t
        while self.r.t < t0 + seconds:
            self.p.stick[:] = stick or 0
            yield

    def ask(self, what, straight=False):
        """Starts a move and waits until it is over. `straight`: steers back to the middle of the lane meanwhile."""
        while self.p.mode not in READY:
            yield
        self.p.stick[:] = 0
        if not self.p.ask(what):
            yield from self.give_up(f"'{what}' was refused")
        t0 = self.r.t
        while self.r.t < t0 + .02 or self.p.mode not in READY:
            if self.r.t > t0 + 25:
                yield from self.give_up(f"'{what}' never ended")
            if straight:
                self.p.stick[1] = clip(STRAIGHT[0] * wrap(math.atan2(-self.r.p[1], STRAIGHT[1]) - self.r.heading) - STRAIGHT[2] * self.r.turn_v, -1, 1)
            yield
        self.p.stick[:] = 0

    def fly(self, x, y, z, speed=2.0, close=.12, calm=.25):
        """Steers to a place in the air with the stick."""
        r, t0, to = self.r, self.r.t, np.array([x, y, z])
        while np.linalg.norm(to - r.p) > close or np.linalg.norm(r.vel) > calm:
            v = 1.7 * (to - r.p)
            v *= min(1, speed / max(1e-6, np.linalg.norm(v)))
            h = self.p.goal_h
            self.p.stick[:] = (v[0] * math.cos(h) + v[1] * math.sin(h)) / pilot.FLY_SPEED, (v[1] * math.cos(h) - v[0] * math.sin(h)) / pilot.FLY_SPEED, clip(v[2] / pilot.CLIMB, -1, 1), clip(-1.5 * wrap(h), -1, 1)
            if r.t > t0 + 15:
                yield from self.give_up("never got to the next obstacle")
            yield
        self.p.stick[:] = 0

    # ---- the course
    def run(self):
        r = self.r
        gap = POLES[1] - POLES[0]
        out = lambda x: pilot.ease(0, WEAVE, (x - .2) / (POLES[0] - .2)) if x < POLES[0] else WEAVE         # straight out to the right side of the first pole
        weave = lambda x: -out(x) * (1 if x < POLES[0] else math.cos(math.pi * (x - POLES[0]) / gap)) * clip((POLES[-1] + 2.0 - x) / 1.4, 0, 1)
        yield from self.wait(.6)
        yield from self.drive(POLES[-1] + .8, 1.25, weave, look=.55)
        self.part()
        yield from self.drive(LIMBO[0] - 1.6, 1.5)
        yield from self.drive(LIMBO[0] + .5, 1.3, duck=-1.0)
        self.part()
        yield from self.drive(WALL[0] - 1.30, 1.65)
        yield from self.ask("flip")
        self.part()
        yield from self.drive(STEP - 1.10, 1.9)
        yield from self.ask("jump")
        self.part()
        yield from self.drive(ONE[1] - 1.0, 2.0)
        yield from self.ask("leap")
        self.part()
        yield from self.drive(JET, 1.8)
        yield from self.ask("long boost", straight=True)
        self.part()
        yield from self.drive(SLOT[0] - 4.2, 1.6)
        yield from self.ask("takeoff")
        yield from self.fly(SLOT[0] - 1.3, 0, SLOT[1], close=.08, calm=.15)
        yield from self.fly(SLOT[0] + 1.2, 0, SLOT[1], speed=1.3, close=.2, calm=1.0)
        self.part()
        yield from self.ask("climb")
        t0 = r.t
        while (min(self.p.at_rung) < 8 or self.p.mode != "climb") and r.t < t0 + 20:
            self.p.stick[:] = 0, 0, float(min(self.p.at_rung) < 8), 0
            yield
        yield from self.ask("wave")
        yield from self.wait(.1, 0, 0, -1, 0)                   # and one rung down again
        self.p.stick[:] = 0
        self.part()
        yield from self.ask("backflip")
        self.part()
        yield from self.fly(CORK, 0, 4.0, close=.10, calm=.12)
        yield from self.ask("corkscrew")
        self.part()
        yield from self.fly(DIVE, 0, 3.6, close=.12)
        yield from self.ask("dive")
        self.part()
        yield from self.fly(LOOP, 0, 1.75, close=.08, calm=.12)
        yield from self.ask("loop")
        self.part()
        yield from self.fly(SWEEP, 0, 2.75, close=.10, calm=.15)
        yield from self.ask("double flip")
        self.part()
        yield from self.fly(END + .25, 0, PODIUM + 1.7, close=.10, calm=.12)
        yield from self.ask("flip to wheels")
        self.part()
        yield from self.wait(.4)
        yield from self.ask("spin")
        yield from self.wait(.3)
        yield from self.ask("dance")
        yield from self.wait(.8)
