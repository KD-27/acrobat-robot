"""The robot's own pilot: driving, jumping, flips, flying as a box, landing and climbing.

You (or a routine) move `stick` and call `ask("backflip")`. The pilot decides how to do it, and only starts a move when
it is safe. Each behaviour is a Python generator that takes one small decision every 2 milliseconds.

In the air it steers the drone pack, and the body follows. `level` is the pack's tilt: 0 means it pushes straight up.
Folded into a box the pack lies flat on the back, so the robot flies face down. To land on its wheels it opens the pack
and hangs its legs down, so that the wheels are right under its balance point.
"""
import math

import mujoco
import numpy as np

from body import D, DT, G, S, UP, clip, limit, wrap

TICK = DT
BOX = D.BOX
BAD = ("Fell over", "Stuck on its back. Press R", "Missed the ladder", "Lost its grip!")      # notes that mean something went wrong
DRIVE_SPEED, DRIVE_TURN, PULL = 2.4, 3.0, 3.0       # m/s, rad/s, m/s2 at full stick
FLY_SPEED, CLIMB, FLY_TURN = 4.5, 2.0, 2.4
TILT_MAX = math.radians(40)
CROUCH = .11                                        # m, how far it ducks with the stick down
SOFT = np.array([1, 1, .25])                        # it turns left and right more gently than it tilts
SOFT_V = np.sqrt(SOFT)
JET = .60                                           # push of the propellers in a jet drive, compared with its weight
FLIP_LEAP = 5.2
QUICK = 34.0                                        # rad/s2, how quickly a flip speeds up and brakes. At 37 the propellers cannot stop it in time, at 26 it does not get round
FLIP = (5.0, 20, 12.0)                              # front flip: kick of the legs, propellers during the jump, turning speed
LEAP = 3.3                                          # m
HANG = .50                                          # m above landing height, where it waits until it has stopped leaning back
JET_STOP = 6.6                                      # m/s, where the push fades. It gets to about 7
CRUISE = 6.6                                        # m/s, its speed in a long jet drive
STEER = .16                                         # rad/s, how fast it can turn in a long jet drive
LONG = 5.2                                          # s, how long the long jet drive pushes
OPEN = .24                                          # s, for the fingers to open fully before a hand pulls away from a rung
STAND_UP = .8                                       # s, to straighten up and close the drone after a jet drive
LOOP = 4.5                                          # m/s round a loop: the propellers have little to spare at 5
DIVE = (8.0, .38)                                   # how high it climbs first (m), and how long it takes to turn upright (s)
CORK = (.64, .8, .8)                                # corkscrew: seconds per roll, push while upright compared with its weight, extra height (m)
LEAD = .08                                          # s, how much earlier the push changes in a corkscrew
DRIFT = .8                                          # rad per m/s, how hard it leans against drifting sideways before one
LOW_FLY = .7                                        # it does not fly lower than this over the floor (m)
OFF = (42, 1.3, .25, .08)                           # leaving the ladder: how far the drone opens (degrees), push while the claws open, seconds before it turns upright and before the hard push
TRICKS = {"flip": (1, 1), "backflip": (1, -1), "roll right": (0, 1), "roll left": (0, -1), "corkscrew": (0, 1, 2, 3.5)}


def unit(v):
    return v / max(1e-9, math.sqrt(v @ v))


def cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def smooth(s):
    """A gentle path from 0 to 1: place, speed, acceleration."""
    s = clip(s, 0.0, 1.0)
    return s ** 3 * (10 - 15 * s + 6 * s * s), 30 * s * s * (1 - s) ** 2, 60 * s * (1 - s) * (1 - 2 * s)


def ease(a, b, f):
    f = clip(f, 0.0, 1.0)
    return a + (b - a) * f * f * (3 - 2 * f)


def turn(axis, a):
    c, s = math.cos(a), math.sin(a)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * k @ k


def flat(h):
    return np.array([[math.cos(h), -math.sin(h), 0], [math.sin(h), math.cos(h), 0], [0, 0, 1.]])


def ground(x, y):
    """Height of the floor here. It knows the playground, as if from a map."""
    return max((h for x0, x1, y0, y1, h in S.FLOORS if x0 <= x <= x1 and y0 < y < y1), default=0.0)


def landing_pose(r, leg, tilt=math.radians(60)):
    """The pose for touching down: pack level, body leaning, and the wheels right under the balance point."""
    d = mujoco.MjData(r.m)
    k = 2 * math.acos(leg / (2 * D.LINK))
    pose = dict(knee=math.degrees(k), pack=math.degrees(math.pi / 2 - tilt), **D.REST)

    def miss(swing):
        mujoco.mj_resetData(r.m, d)
        d.qpos[3:7] = math.cos(tilt / 2), 0, math.sin(tilt / 2), 0
        d.qpos[r.q["pack"]] = math.pi / 2 - tilt
        for s in "LR":
            for j, a in dict(pose, hip=math.degrees(swing - k / 2)).items():
                if j != "pack":
                    d.qpos[r.q[f"{s}_{j}"]] = math.radians(a)
        mujoco.mj_forward(r.m, d)
        return (d.geom_xpos[r.tyre[0]][0] + d.geom_xpos[r.tyre[1]][0]) / 2 - d.subtree_com[r.body][0]

    lo, hi = math.radians(-110), math.radians(20)           # swinging the legs back moves the wheels back
    for _ in range(30):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if miss(mid) > 0 else (lo, mid)
    return dict(pose, hip=math.degrees(lo - k / 2)), tilt, float(d.subtree_com[r.body][2] - d.geom_xpos[r.tyre[0]][2] + D.WHEEL_R)


class Pilot:
    LAND = None

    def __init__(self, robot):
        self.r = robot
        self.stick = np.zeros(4)            # forward, left, up, turn left: -1 to 1
        self.mode, self.note, self.log = "drive", "On two wheels", []
        self.stuck = 0.0
        self.trim, self.sum = np.zeros(3), np.zeros(3)                  # what it has learned about its motors and the wind
        if Pilot.LAND is None:
            Pilot.LAND, Pilot.LAND_TIP, Pilot.LAND_HIGH = landing_pose(robot, .30)
        self.hold(robot.p, robot.heading)
        self.now = self.off() if robot.leg_pose else self.drive()

    def say(self, text):
        self.note = text
        self.log.append((round(self.r.t, 2), text))

    def tick(self):
        try:
            next(self.now)
        except StopIteration:
            self.now = self.fly() if self.r.leg_pose else self.drive()
        r = self.r
        r.step()
        if r.leg_pose and self.mode in ("busy", "trick") and self.note != "Fell over":
            self.stuck = self.stuck + TICK if r.z[2] < -.2 and r.bumped else 0.0
            if self.stuck > .4:                                     # on its back on the floor: stop trying
                self.now = self.fell()

    def ask(self, what):
        """Start a move, if it is safe now. Returns whether it was accepted."""
        m, go = self.mode, None
        if m == "drive":
            go = {"takeoff": self.take_off, "jump": self.jump, "backflip": lambda: self.somersault(-1), "flip": lambda: self.somersault(1),
                  "leap": self.leap, "flip leap": lambda: self.leap(flip=True), "spin": self.spin, "dance": self.dance, "boost": self.boost, "long boost": lambda: self.boost(LONG)}.get(what)
        elif m == "off":
            go = {"takeoff": self.lift_off, "drive": self.lift_off}.get(what)
        elif m == "fly":
            if abs(self.r.w[2]) > .5:                               # still turning: coast to a stop instead of stopping dead
                self.goal_h = self.r.heading + .25 * self.r.w[2]
            if what in TRICKS:
                go = lambda: self.trick(*TRICKS[what], name=what)
            else:
                go = {"double flip": lambda: self.trick(1, 1, 2, name=what), "loop": self.loop, "drive": self.land, "home": self.home, "platform": self.platform,
                      "climb": self.grab, "dive": self.dive, "flip to wheels": self.flip_to_wheels}.get(what)
        elif m == "climb":
            go = {"let go": self.let_go, "takeoff": self.let_go, "backflip": self.flip_off, "wave": lambda: self.next_rung(wave=True)}.get(what)
        if go is None:
            return False
        self.now = go()
        return True

    # ---- steering in the air
    def hold(self, p, heading):
        self.goal, self.goal_v, self.goal_a, self.goal_h = np.array(p, float), np.zeros(3), np.zeros(3), heading

    def stop(self):
        """Brake and stay here, but not on the floor."""
        r = self.r
        self.hold(r.p + .2 * r.vel, self.goal_h)
        self.goal[2] = max(self.goal[2], ground(*r.p[:2]) + LOW_FLY)

    def face(self, want, force, rate=np.zeros(3), firm=12.0, learn=False, least=None, keep=False):
        """Turn the pack towards the wanted tilt while pushing with this force."""
        r = self.r
        E = want.T @ r.R
        ex, ey, far = float(E[2, 1]), -float(E[2, 0]), 1.0             # which way it leans wrong. Kept apart from which way it faces wrong,
        if E[2, 2] < 0:                                               # or it would lean the wrong way after it has been spun round
            far = 1 / max(.05, math.hypot(ex, ey))
        e = np.array([ex * far, ey * far, clip(math.atan2(E[1, 0] - E[0, 1], E[0, 0] + E[1, 1]), -.6, .6)])
        acc = -firm ** 2 * SOFT * e - 1.6 * firm * SOFT_V * (r.w - E.T @ rate)
        if learn and max(map(abs, e.tolist())) < .12 and max(map(abs, r.w.tolist())) < .8:
            self.trim = limit(self.trim - r.I @ (SOFT * e) * 260 * TICK, -2.5, 2.5)
        r.spread(force, r.I @ acc + cross(r.w, r.I @ r.w) + self.trim, least, keep)

    def steer(self, most=TILT_MAX, firm=12.0):
        """Fly to the goal: place, speed, acceleration and heading."""
        r = self.r
        e = limit(self.goal - r.p, -.8, .8)
        self.sum = limit(self.sum + e * TICK * (np.abs(e) < .25), -.5, .5)
        a = 5.5 * e + 3.9 * (self.goal_v - r.vel) + 3.0 * self.sum + self.goal_a
        push = a + G * UP
        push[2] = max(3.0, push[2])
        side, top = math.hypot(push[0], push[1]), push[2] * math.tan(most)
        if side > top:
            push[:2] *= top / side
        z = unit(push)
        x = unit(cross(np.array([-math.sin(self.goal_h), math.cos(self.goal_h), 0]), z))
        self.face(np.array([x, cross(z, x), z]).T, D.TOTAL * max(.5, push @ r.z), learn=r.z[2] > .8, firm=firm)

    def balance(self, level, rate=0.0, force=0.0, firm=13.0):
        """In a jump: only hold the pack at this tilt (rad, forwards)."""
        self.face(flat(self.goal_h) @ turn((0, 1, 0), level), force, np.array([0, rate, 0]), firm=firm)

    def level(self):
        """Tilt of the pack now: 0 pushes up, positive leans ahead."""
        return self.r.tilt - math.pi / 2 + self.r.at("pack")

    def fell(self):
        r = self.r
        self.mode = "busy"
        self.say("Fell over")
        r.want[:] = 0
        r.leg_pose = True
        r.pose(**BOX)
        for _ in range(500):
            yield
        yield from self.off()

    def off(self):
        self.mode = "off"
        while True:
            self.r.want[:] = 0
            yield

    # ---- flying as a box
    def fly(self, home=None):
        r = self.r
        self.mode = "fly"
        r.leg_pose = True
        r.pose(**BOX)
        self.hold(r.p + .25 * r.vel if home is None else home, self.goal_h)
        self.goal_v = r.vel * .5
        while True:
            f, l, u, t = self.stick
            c, s = math.cos(self.goal_h), math.sin(self.goal_h)
            v = np.array([FLY_SPEED * (f * c - l * s), FLY_SPEED * (f * s + l * c), CLIMB * u])
            v[2] = max(v[2], -1.6 * max(0.0, r.p[2] - ground(*r.p[:2]) - LOW_FLY))              # slow down before the floor
            self.goal_v += limit(v - self.goal_v, -6 * TICK, 6 * TICK)
            self.goal += self.goal_v * TICK
            self.goal[2] = max(ground(*r.p[:2]) + LOW_FLY, self.goal[2])
            self.goal = r.p + limit(self.goal - r.p, -.8, .8)
            self.goal_h += FLY_TURN * t * TICK
            self.steer()
            if r.z[2] < -.2 and r.bumped:
                yield from self.fell()
            yield

    def go(self, place, heading=None, speed=1.5, close=.08, wait=.2, most=3.0):
        """Fly to a place and settle there."""
        r = self.r
        a, ha = self.goal.copy(), self.goal_h
        place = np.array(place, float)
        dh = 0 if heading is None else wrap(heading - ha)
        T = max(.5, 1.9 * np.linalg.norm(place - a) / speed, 1.9 * abs(dh) / 2.2)
        v0, self.goal_v = self.goal_v.copy(), np.zeros(3)           # carry on from the speed it has now
        n, calm = 0, 0.0
        while calm < wait and n * TICK < T + most:
            q, dq, ddq = smooth(n * TICK / T)
            i = min(1.0, n * TICK / T)
            self.goal, self.goal_v, self.goal_a, self.goal_h = a + q * (place - a) + v0 * T * i * (1 - i) ** 2, dq * (place - a) / T + v0 * (1 - i) * (1 - 3 * i), ddq * (place - a) / T ** 2, ha + q * dh
            self.steer()
            ok = n * TICK > T and np.linalg.norm(r.p - place) < close and np.linalg.norm(r.vel) < .2
            calm = calm + TICK if ok else 0.0
            n += 1
            yield
        self.goal_v, self.goal_a = np.zeros(3), np.zeros(3)

    def platform(self):
        """Lands on the first blue platform, facing the gap."""
        self.mode = "busy"
        self.say("To the platform")
        self.stop()
        x0, _, y0, y1, h = S.FLOORS[0]
        high = h + 1.6
        yield from self.go((*self.goal[:2], max(high, self.goal[2])), speed=2.6, close=.4, wait=0, most=1)
        yield from self.go((x0 + .7, (y0 + y1) / 2, high), 0.0, speed=3.2, close=.1)
        yield from self.land()

    def home(self):
        self.mode = "busy"
        self.say("Flying home")
        self.stop()
        yield from self.go((0, 0, 1.6), 0.0, speed=2.6, close=.15)
        self.say("Flying")
        yield from self.fly()

    def lift_off(self):
        """From the floor, already folded."""
        r = self.r
        if r.z[2] < .6:
            self.say("Stuck on its back. Press R")
            yield from self.off()
        self.mode = "busy"
        self.say("Taking off")
        self.hold(r.p, r.heading)
        yield from self.go(r.p + (0, 0, 1.2), speed=1.4)
        self.say("Flying")
        yield from self.fly()

    # ---- between ground and air
    def spring(self, low=.17, crouch=.30, push=125.0, kick=0.0, nose=0.0, open_=None, boost=0.0):
        """Crouch, then jump with the legs."""
        r = self.r
        self.mode = "busy"
        l0, t0, a0 = r.leg, r.t, r.a
        if open_ is not None:
            r.pose(pack=open_)
        r.want[:] = D.THRUST_IDLE                                   # propellers spin up while it crouches
        while r.t < t0 + crouch:
            r.leg = ease(l0, low, (r.t - t0) / (crouch - .05))
            if boost and r.t > t0 + crouch - .06:
                r.want[:] = boost
            r.a = a0 + (nose * G - a0) * min(1, (r.t - t0) / .15)
            r.v += r.a * DT
            r.ride()
            yield
        t0, r.kick = r.t, kick
        while r.lm < D.LEG_MAX - .012 and r.t < t0 + .35 and not (r.flying and r.t > t0 + .04):
            r.ride(push=push * clip((D.LEG_MAX + .02 - r.lm) / .06, .3, 1))
            yield
        r.kick, r.a = 0.0, 0.0
        r.leg_pose = True
        r._hold()
        self.goal_h = r.heading
        self.trim[:] = 0

    def touchdown(self, tip, fade=.15, stand=.6):
        """The wheels are down: carry on at the speed it has, soak up the fall, let the propellers go, stand up."""
        r = self.r
        self.mode = "busy"
        r.leg_pose = False
        r.sense()
        r.slip, r.leg, r.roll, r.a = 0.0, max(.22, min(.30, r.lm)), 0.0, 0.0
        r.yaw, r.turn = r.heading, 0.0
        r.v = float(r.vel @ (math.cos(r.heading), math.sin(r.heading), 0))
        r.stiff, r.soft = 700.0, 85.0
        r.pose(claw=0, **D.REST)
        t0, w0, l0 = r.t, r.thrust.copy(), r.leg
        while r.t < t0 + stand:
            s = r.t - t0
            r.want = w0 * max(0.0, 1 - s / fade)
            r.tip = ease(tip, 0.0, s / stand)
            if s > fade:
                r.pose(pack=0)
            r.leg = ease(l0, D.LEG, (s - .15) / (stand - .15))
            r.ride()
            if self.toppled():
                yield from self.fell()
            yield
        r.want[:] = 0
        r.tip, r.stiff, r.soft = 0.0, 700.0, 48.0

    def toppled(self):
        r = self.r
        return bool(r.bumped & {"body", "pack", "L_thigh", "R_thigh"}) and r.weight < 25 or abs(r.tilt) > 1.35 or abs(r.bank) > 1.0

    def take_off(self):
        r = self.r
        self.say("Up and away!")
        yield from self.spring(open_=62)
        r.pose(**BOX)
        self.hold(r.p, r.heading)
        self.goal_v = r.vel.copy()
        top = r.p + r.vel * .55
        top[2] = max(top[2], r.p[2] + .9)
        yield from self.go(top, speed=2.4, close=.2, wait=.05, most=1.5)
        self.say("Flying")
        yield from self.fly()

    def land(self):
        r = self.r
        self.mode = "busy"
        self.say("Unfolding")
        self.hold(r.p + .3 * r.vel, self.goal_h)
        h = ground(*self.goal[:2])
        yield from self.go((*self.goal[:2], max(h + .9, min(self.goal[2], h + 1.3))), speed=1.8, close=.15, wait=.05, most=2)
        r.pose(claw=0, **self.LAND)
        t0 = r.t
        while not r.settled() and r.t < t0 + 3 or r.t < t0 + .4:
            self.steer()
            yield
        self.say("Landing")
        yield from self.descend(.9)

    def descend(self, quickest):
        """Down onto the wheels, slower as the floor gets near."""
        r = self.r
        self.mode = "busy"
        while r.weight < 16:
            h = ground(*r.p[:2])
            low = min(r.d.geom_xpos[g][2] for g in r.tyre) - D.WHEEL_R - h
            goal_v = np.array([0, 0, -clip(1.6 * low, .22, quickest)])
            self.goal_v += limit(goal_v - self.goal_v, -9 * TICK, 9 * TICK)
            self.goal += self.goal_v * TICK
            self.goal[2] = max(self.goal[2], r.p[2] - .25)
            self.steer()
            if r.bumped and self.toppled():
                yield from self.fell()
            yield
        yield from self.touchdown(r.tilt)
        self.say("On two wheels")
        yield from self.drive()

    # ---- on two wheels
    def drive(self):
        r = self.r
        self.mode = "drive"
        r.leg_pose = False
        r.want[:] = 0
        r.yaw, r.turn, r.a, r.tip, r.roll_v = r.heading, 0.0, 0.0, 0.0, 0.0
        r.pose(pack=0, claw=0, **D.REST)
        while True:
            f, l, u, t = self.stick
            want = DRIVE_SPEED * f
            pull = PULL * (1 - .55 * min(1, abs(r.turn_v) / DRIVE_TURN))
            r.a += clip(clip((want - r.v) / .15, -pull, pull) - r.a, -25 * DT, 25 * DT)
            r.v = clip(r.v + r.a * DT, r.speed - 1.0, r.speed + 1.0)
            w = clip(DRIVE_TURN * (l + t), -DRIVE_TURN, DRIVE_TURN) * min(1, .62 / max(.5, abs(r.speed)))
            w *= clip(1.15 - 3.0 * abs(r.lean), .2, 1)                      # leaning hard: turn gently, or it is flung sideways
            # lean into the turn first, then turn only as hard as the lean allows
            r.roll += clip(clip(-.9 * r.speed * w / G, -.11, .11) - r.roll, -1.1 * DT, 1.1 * DT)
            if abs(r.speed) > .3:
                a, b = sorted(((-G * r.bank - 1.0) / r.speed, (-G * r.bank + 1.0) / r.speed))
                w = math.copysign(min(abs(w), max(.25, abs(clip(w, a, b)) if w * clip(w, a, b) > 0 else 0)), w)
            r.turn += clip(w - r.turn, -9 * DT, 9 * DT)
            r.yaw = r.heading + clip(wrap(r.yaw + r.turn * DT - r.heading), -.4, .4)
            r.leg += clip(D.LEG + (.05 if u > 0 else CROUCH) * u - r.leg, -.4 * DT, .4 * DT)
            r.ride()
            if r.air > .05:
                yield from self.drop()
            if self.toppled():
                yield from self.fell()
            yield

    def drop(self):
        """Rolled off an edge: keep upright with the propellers until the wheels touch."""
        r = self.r
        r.leg_pose = True
        self.goal_h = r.heading
        self.trim[:] = 0
        k = 2 * math.acos(.30 / (2 * D.LINK))
        tilt = r.tilt
        while r.weight < 8 and not self.toppled():
            hip, _ = r.posture(-math.atan2(r.cx, r.cz))
            r.pose(hip=math.degrees(hip - r.tilt - k / 2), knee=math.degrees(k))
            self.balance(-math.atan2(r.cx, r.cz) - math.pi / 2 + r.at("pack"))
            yield
        r.want[:] = 0
        yield from self.touchdown(0.0, stand=.4)
        self.mode = "drive"
        self.r.yaw = self.r.heading

    def soar(self, turns=0, top=10.0, quick=QUICK):
        """The part of a jump in the air. The propellers steer the tilt, the legs fold and reach for the floor."""
        r = self.r
        t0, land = r.t, self.LAND
        r.turned, level = r.tilt, self.level()
        rate = clip(r.tilt_v, -6, 6)
        end = 2 * math.pi * turns
        while r.t < t0 + .06 or r.weight < 8:
            left = end - level
            want = math.copysign(min(top, math.sqrt(2 * .8 * quick * abs(left))), left)
            rate += clip(want - rate, -quick * DT, quick * DT)
            if abs(left) < .02 and abs(rate) < 1.5:
                level, rate = end, 0.0
            now = r.turned - math.pi / 2 + r.at("pack")
            level = now + clip(level + rate * DT - now, -.6, .6)          # the plan waits for the body
            if turns and abs(left) > 2.0:
                r.pose(hip=-104, knee=150, pack=22, **D.REST)
            else:
                r.pose(**land)
            # hold itself up a little while it still has to turn, and brake a hard landing
            lift = .75 * G if turns and abs(left) > .3 else clip((-r.vel[2] - 1.0) * 9, 0, 1.6 * G)
            self.balance(level, rate, D.TOTAL * lift * max(0.0, math.cos(level)), firm=15)
            if r.t > t0 + 3 or (r.bumped and self.toppled() and r.t > t0 + .15):
                yield from self.fell()
            yield

    def jump(self):
        self.say("Jump!")
        yield from self.spring(open_=self.LAND["pack"])
        yield from self.soar()
        yield from self.touchdown(self.r.tilt)
        self.say("On two wheels")
        yield from self.drive()

    def somersault(self, way):
        self.say("Backflip!" if way < 0 else "Front flip!")
        yield from self.spring(open_=60, kick=-15.0 if way < 0 else FLIP[0], push=134, low=.16, boost=D.THRUST_MAX if way < 0 else FLIP[1])
        yield from self.soar(way, 10.0 if way < 0 else FLIP[2])
        yield from self.touchdown(self.r.tilt)
        self.say("On two wheels")
        yield from self.drive()

    def leap(self, flip=False):
        """Jump, open the drone and dive forwards at full power, then land running."""
        r = self.r
        self.say("Flip over the gap!" if flip else "Leap!")
        if flip:
            yield from self.spring(open_=62, crouch=.26)
            start, t0 = r.p.copy(), r.t
            r.pose(**BOX)
            while r.t < t0 + .36:                                               # climb first, then there is room to turn over
                self.face(flat(self.goal_h) @ turn((0, 1, 0), .02), D.TOTAL * (G + 9.5))
                yield
            yield from self.over(1, 1, 1, .02, slower=1.1)            # the heaviest ones cannot follow a faster one
            self.mode = "busy"
        else:
            yield from self.spring(open_=62, crouch=.26)
            start = r.p.copy()
        c, s = math.cos(r.heading), math.sin(r.heading)
        ahead = np.array([c, s, 0])
        if flip:
            r.pose(**self.LAND)
        else:
            r.pose(hip=-35, knee=50, shoulder=110, elbow=25, pack=34)           # stretched out, arms first
        end = start + (FLIP_LEAP if flip else LEAP) * ahead
        end[2] = ground(*end[:2]) + self.LAND_HIGH - .06
        p0, v0, T = r.p.copy(), r.vel.copy(), .9 + .5 * (r.p[2] - end[2]) if flip else 1.6
        v1, a0 = (.3 if flip else 1.6) * ahead - .7 * UP, np.array([0, 0, -1.0])
        # the smoothest path that starts as it is moving now and arrives at the right place and speed
        A = np.array([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]])
        k3, k4, k5 = np.linalg.solve(A, np.array([end - p0 - v0 * T - a0 * T * T / 2, v1 - v0 - a0 * T, -a0]))
        self.hold(p0, r.heading)
        t0, ready, high, path = r.t, False, 0.0, self.goal
        while r.t < t0 + .2 or r.weight < 8:
            t = r.t - t0
            if t > .55 * T and not ready:
                ready = True
                r.pose(**self.LAND)
            if t < T:
                path = p0 + v0 * t + a0 * t * t / 2 + k3 * t ** 3 + k4 * t ** 4 + k5 * t ** 5
                self.goal_v = v0 + a0 * t + 3 * k3 * t * t + 4 * k4 * t ** 3 + 5 * k5 * t ** 4
                self.goal_a = a0 + 6 * k3 * t + 12 * k4 * t * t + 20 * k5 * t ** 3
            else:
                self.goal_a[:] = 0
                self.goal_v = v1.copy()
                path = path + v1 * TICK
            # still leaning back to brake: stay just above the floor until it is upright enough to land
            least = ground(*r.p[:2]) + self.LAND_HIGH + HANG
            if t > .4 * T and self.level() < -.25 and path[2] < least:
                high, self.goal_v[2] = max(high, least - path[2]), 0.0
            else:
                high = max(0.0, high - .6 * TICK)
            self.goal = path + high * UP
            self.steer(math.radians(38), firm=11)
            if self.toppled() and r.bumped or t > 4:
                yield from self.fell()
            yield
        yield from self.touchdown(r.tilt)
        self.say("On two wheels")
        yield from self.drive()

    def spin(self, turns=3):
        r = self.r
        self.mode = "busy"
        self.say("Spin!")
        r.v = r.a = r.roll = 0.0
        left, w = 2 * math.pi * turns, 0.0
        while left > 0:
            w = min(5.0, w + 7 * DT, math.sqrt(2 * 6 * left) + .3)
            left -= w * DT
            r.turn = w
            r.yaw = wrap(r.heading + clip(wrap(r.yaw + w * DT - r.heading), -.4, .4))
            r.leg += clip(.24 - r.leg, -.3 * DT, .3 * DT)
            r.ride()
            if self.toppled():
                yield from self.fell()
            yield
        r.turn = 0.0
        self.say("On two wheels")
        yield from self.drive()

    def dance(self):
        r = self.r
        self.mode = "busy"
        self.say("Dance")
        t0, y0 = r.t, r.heading
        r.v = r.a = 0.0
        while r.t < t0 + 6.4:
            t = r.t - t0
            f = min(1, t / .6, (6.4 - t) / .6)
            beat = 2 * math.pi * t / 1.6
            r.roll, r.roll_v = .13 * f * math.sin(beat), 0.0
            r.leg = .265 + .035 * f * math.cos(2 * beat)
            r.turn = 0.0
            r.yaw = y0 + .45 * f * math.sin(beat / 2)
            r.tip = .18 * f * math.sin(2 * beat)
            swing = 40 * math.sin(beat)
            r.pose(L_shoulder=70 + swing, R_shoulder=70 - swing, elbow=60)
            r.ride()
            if self.toppled():
                yield from self.fell()
            yield
        r.tip = 0.0
        self.say("On two wheels")
        yield from self.drive()

    # ---- acrobatics in the air
    def trick(self, axis, way, turns=1, ahead=0.0, name="flip"):
        """Turns over in the air: axis 0 rolls, 1 flips. With a speed ahead, the rolls make a corkscrew."""
        r = self.r
        self.mode = "busy"
        self.stop()
        low = ground(*r.p[:2]) + 2.0 + .7 * (turns - 1)
        low += CORK[2] if ahead else 0
        yield from self.steady_first()
        if r.p[2] < low:
            yield from self.go((*self.goal[:2], low), speed=2.4, close=.2, wait=.05)
        self.mode = "trick"
        self.say(name.capitalize() + "!")
        h = self.goal_h = r.heading                                 # it may still face another way than asked: turn over the way it faces now
        home = self.goal.copy()
        T, climb = (.62 if axis == 1 else CORK[0] if ahead else .72) * turns + .08, 3.0 + 1.9 * (turns - 1)
        up, along = flat(h), np.array([math.cos(h), math.sin(h), 0])
        while ahead and self.goal_v @ along < ahead:                # get up to speed first
            self.goal_a = 5.0 * along
            self.goal_v = self.goal_v + self.goal_a * TICK
            self.goal = self.goal + self.goal_v * TICK
            self.steer()
            yield
        self.goal_a = np.zeros(3)
        t0 = r.t
        while r.vel[2] < climb and r.t < t0 + 1.2:                  # throw itself upwards
            lean = clip(DRIFT * float(up[:, 1] @ r.vel), -.2, .2) if ahead else 0.0         # straight up, not off to one side
            self.face(up @ turn((1, 0, 0), lean), D.TOTAL * (G + 9.5))
            yield
        h = self.goal_h = r.heading
        up = flat(h)
        line = np.eye(3)[axis] * way
        lead = LEAD * 2 * math.pi * turns / T if ahead else 0.0     # the push comes a little late, which would throw a corkscrew sideways
        for n in range(int(T / TICK)):                              # and turn over
            q, dq, _ = smooth(n * TICK / T)
            a = 2 * math.pi * turns * q
            self.face(up @ turn(line, a), D.TOTAL * G * (CORK[1] if ahead else .45) * max(0.0, math.cos(a + lead * dq)) + 1, line * dq * 2 * math.pi * turns / T, firm=17)
            yield
        self.mode = "busy"
        if ahead:
            home = np.array([*(r.p + .6 * r.vel)[:2], home[2]])
        self.goal, self.goal_v = np.array([*(r.p if ahead else home)[:2], r.p[2]]), r.vel * (.7, .7, 0) if ahead else np.zeros(3)
        self.goal[2] = max(low - .6, r.p[2] + .12 * r.vel[2])
        yield from self.go(home, h, speed=2.4, close=.2, wait=.1)
        self.say("Flying")
        yield from self.fly(home)

    def loop(self, v=LOOP):
        """A big vertical loop, tight at the top. Upside down up there, the propellers pull it round."""
        r = self.r
        self.mode = "busy"
        self.stop()
        h = self.goal_h
        ahead, left = np.array([math.cos(h), math.sin(h), 0]), np.array([-math.sin(h), math.cos(h), 0])
        yield from self.go((*self.goal[:2], ground(*r.p[:2]) + 1.7), speed=2.4, close=.2, wait=.1)
        self.mode = "trick"
        self.say("Loop!")
        a, start, q, t, before = 6.0, self.goal.copy(), 0.0, 0.0, None
        T1 = v / a
        while q < 2 * math.pi:
            t += TICK
            if t < T1:
                self.goal, self.goal_v, self.goal_a = start + ahead * .5 * a * t * t, ahead * a * t, ahead * a
            else:
                bend = .60 * (1 - .35 * math.cos(q))                    # 1 / radius: wide at the bottom, tight at the top
                q += v * bend * TICK
                self.goal_v = v * (math.cos(q) * ahead + math.sin(q) * UP)
                self.goal = self.goal + self.goal_v * TICK
                self.goal_a = v * v * bend * (-math.sin(q) * ahead + math.cos(q) * UP)
            push = 6 * (self.goal - r.p) + 4 * (self.goal_v - r.vel) + self.goal_a + G * UP
            push -= (push @ left) * left * .5
            z = unit(push)
            x = unit(cross(left, z))
            want = np.array([x, cross(z, x), z]).T
            rate = np.zeros(3)
            if before is not None:
                E = before.T @ want
                rate = limit(np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2 / TICK, -14, 14)
            before = want
            self.face(want, D.TOTAL * max(1.0, push @ r.z), rate, firm=15)
            yield
        self.mode = "busy"
        self.hold(r.p + .35 * r.vel, h)
        self.goal[2] = max(self.goal[2], ground(*r.p[:2]) + 1.4)
        yield from self.go(self.goal, speed=2, close=.3, wait=.05, most=2)
        self.say("Flying")
        yield from self.fly()

    def steady_first(self, seconds=1.0):
        """Wait until it is folded and calm. It coasts out of a turn, because the propellers can only turn it weakly."""
        r, t0 = self.r, self.r.t
        while not r.settled() or (r.t < t0 + seconds and (max(map(abs, r.vel.tolist())) > .8 or max(map(abs, r.w.tolist())) > .5)):
            if abs(r.w[2]) > .5:
                self.goal_h = r.heading + .25 * r.w[2]
            self.steer()
            yield

    # ---- climbing
    def rung(self, i, side=0):
        L = S.LADDER
        return np.array([L["x"], L["y"] + (D.SHOULDER[1] - D.INWARD) * (1 - 2 * side), S.rung(i)])

    def steady(self, force, tilt=.06, firm=9.0):
        """Between flying and hanging: the propellers let go of the weight slowly and keep the body straight."""
        self.face(turn((0, 1, 0), tilt - math.pi / 2 + self.r.at("pack")), force, firm=firm, keep=True)

    def grab(self, i=5):
        """Flies to the ladder, reaches out with both claws and holds a rung."""
        r = self.r
        self.mode = "busy"
        self.say("Going for the ladder")
        self.hold(r.p + .3 * r.vel, self.goal_h)
        L, bar = S.LADDER, S.rung(i)
        spot = np.array([L["x"] - 1.2, L["y"], bar])
        away = r.p[:2] - (L["x"], L["y"])
        if away[0] > -.8:                                               # go round it, not through it
            side = 1 if away[1] > 0 else -1
            yield from self.go((r.p[0], L["y"] + side * 1.6, max(bar, r.p[2])), speed=3, close=.4, wait=0, most=1)
            yield from self.go((spot[0], L["y"] + side * 1.6, max(bar, r.p[2])), 0.0, speed=3, close=.4, wait=0, most=1)
        yield from self.go(spot, 0.0, speed=2.8, close=.12, wait=.1)
        self.say("Reaching out")
        r.pose(**dict(self.LAND, shoulder=60, elbow=60))
        r.pose(claw=75)
        t0 = r.t
        while r.t < t0 + .5 or (not r.settled() and r.t < t0 + 3):
            self.steer()
            yield
        for attempt in range(3):
            # stand off, then come in slowly. The arms aim at the bar all the time
            mid = (r.d.xpos[r.arm[0]] + r.d.xpos[r.arm[1]]) / 2 - r.p
            hold = np.array([L["x"] - .272 - mid[0], L["y"], bar - .02 - mid[2]])
            yield from self.go(hold - (.22, 0, 0), 0.0, speed=1.0, close=.04, wait=.2)
            t0, near = r.t, 0.0
            while r.t < t0 + 6 and near < .06:
                s = min(1.0, (r.t - t0) / 1.6)
                self.goal = hold - (.22 * (1 - s), 0, 0)
                self.goal_v = np.array([.22 / 1.6 if s < 1 else 0, 0, 0])
                miss = 0.0
                for k in (0, 1):
                    r.follow(k, self.rung(i, k))
                    e = r.hand(k) - self.rung(i, k)
                    miss = max(miss, math.hypot(e[0], e[2]))
                near = near + TICK if miss < .010 else 0.0
                self.steer()
                yield
            r.pose(claw=0)
            t0 = r.t
            while r.t < t0 + .45:
                for k in (0, 1):
                    r.follow(k, self.rung(i, k))
                self.steer()
                yield
            if all(self.closed(k) for k in (0, 1)) and near:
                break
            r.pose(claw=75)
            yield from self.go(hold - (.35, 0, 0), 0.0, speed=1.0, close=.1, wait=.2)
        else:
            self.say("Missed the ladder")
            yield from self.fly()
        self.at_rung, self.off_for, self.tries = [i, i], [0.0, 0.0], []
        self.say("Got it!")
        yield from self.settle()
        yield from self.climb()

    def closed(self, k):
        """The claw is shut round something: its fingers met, and the middle of the claw is on a rung."""
        r, L = self.r, S.LADDER
        h = r.hand(k)
        near = round((h[2] - L["low"]) / L["step"])
        shut = max(r.at("LR"[k] + "_front"), r.at("LR"[k] + "_rear")) < .25
        return shut and 0 <= near < L["n"] and math.hypot(h[0] - L["x"], h[2] - S.rung(near)) < .03

    DX, HIGH, LOW = .190, .197, .017        # shoulder to ladder; upper and lower hand above the shoulder

    def hang_on(self, shoulder, hands=(0, 1), push=0.0):
        """The holding arms keep the shoulders at this place and carry the weight."""
        r = self.r
        load = push * r.z - D.TOTAL * G * UP                                    # what the hands have to pull on their bars
        self.share = [min(1.0, a + DT / .35) for a in self.share]                       # a hand that has just closed takes its part bit by bit
        parts = [self.share[k] if k in hands else 0.0 for k in (0, 1)]
        # hang level. Only when it is off to one side, lean a little, so that it climbs back to the middle
        lean = self.going * clip(2.0 * (self.shoulders()[1] - S.LADDER["y"]), -.07, .07) if self.going else 0.0        # other way round on the way down, like steering in reverse
        W = turn((1, 0, 0), lean) @ turn((0, 1, 0), .06)
        for k in (0, 1):
            if k in hands:
                at = shoulder + W @ (0, D.SHOULDER[1] * (1 - 2 * k), 0)
                now, was, there = r.d.xpos[r.arm[k]].tolist(), self.sag[k].tolist(), at.tolist()
                self.sag[k] = [clip(was[i] + 3.0 * DT * (there[i] - now[i]), -.07, .07) if i != 1 else 0.0 for i in range(3)]        # arms give a little under the weight
                r.follow(k, self.rung(self.at_rung[k], k), shoulder=at + self.sag[k], frame=W)
                r.carry(k, load * parts[k] / max(.01, sum(parts)))
            else:
                r.help.update({f"{'LR'[k]}_{j}": 0.0 for j in ("shoulder", "elbow")})
        # the wheels stand on the rails: both help to lift, and the difference steers it back to the middle
        steer = clip(140 * (lean - r.bank) - 12 * r.bank_v, -20, 20)
        r.roll_up, r.roll_v = (0.0, 0.0), 0.0
        if self.on_rails:                                                       # and they turn as fast as the arms move the body
            r.roll_v = clip((shoulder[2] - self.was) / DT, -.8, .8) / D.WHEEL_R
            r.roll_up = tuple(D.WHEEL_R * ((3 if self.going < 0 else 10) + s * steer) + .06 * (r.roll_v - r.d.qvel[v[2]]) for s, v in zip((1, -1), r.legv))
            # hanging from one hand twists it. The foot on that side presses harder, and both feet turn it straight again
            R = r.d.xmat[r.body]
            twist = clip(36 * math.atan2(R[3], R[0]) + 4.5 * r.turn_v - 2.6 * (parts[0] - parts[1]) / max(.01, sum(parts)), -14, 14)
            r.help["L_hip"], r.help["R_hip"] = twist, -twist
        self.was = shoulder[2]

    def feet(self):
        """Wheels on the rails, pressing lightly. They roll along as the arms pull it up."""
        self.r.pose(hip=-52, knee=47, pack=0)
        self.on_rails = True

    def shoulders(self):
        r = self.r
        return (r.d.xpos[r.arm[0]] + r.d.xpos[r.arm[1]]) / 2

    def settle(self, seconds=1.1):
        """From hovering to hanging: the arms take over the weight."""
        r = self.r
        self.trim[:] = 0
        self.r.pose(hip=-15, knee=60)
        self.sag, self.share, self.on_rails, self.going, self.was = np.zeros((2, 3)), [1.0, 1.0], False, 0, 0.0
        a = self.shoulders().copy()
        b = np.array([S.LADDER["x"] - self.DX, S.LADDER["y"], S.rung(min(self.at_rung)) - (self.HIGH if self.at_rung[0] == self.at_rung[1] else self.LOW)])
        t0, tilt0 = r.t, r.tilt
        while r.t < t0 + seconds:
            s = (r.t - t0) / seconds
            force = ease(D.TOTAL * G, 0, s)
            if s > .75:
                self.feet()
            self.hang_on(a + (b - a) * ease(0, 1, s), push=force)
            self.steady(force, ease(tilt0, .06, s * 1.2))
            if self.slipped():
                yield from self.lost()
            yield
        self.spot = b

    def elbow(self, hand, shoulder):
        """Where the elbow goes when the hand is there."""
        v = (hand - shoulder) * (1, 0, 1)
        far = min(D.UPPER + D.HAND - .004, max(.055, math.sqrt(v @ v)))
        c = clip((D.UPPER ** 2 + far ** 2 - D.HAND ** 2) / (2 * D.UPPER * far), -1, 1)
        u, a = unit(v), math.acos(c)
        return shoulder * (1, 0, 1) + D.UPPER * np.array([u[0] * c + u[2] * math.sin(a), 0, u[2] * c - u[0] * math.sin(a)])

    def gone(self, k):
        """This claw has really come off. A rattle on the bar does not count."""
        self.off_for[k] = 0.0 if self.closed(k) else self.off_for[k] + DT
        return self.off_for[k] > .12

    def slipped(self):
        return all([self.gone(k) for k in (0, 1)])

    def lost(self):
        """Both claws came off: catch itself with the propellers."""
        self.r.help, self.r.roll_up, self.r.roll_v = {}, (0.0, 0.0), 0.0
        self.say("Lost its grip!")
        self.hold(self.r.p - (.5, 0, 0), 0.0)
        yield from self.fly()

    def climb(self):
        """Holding on. Up on the stick climbs, hand over hand."""
        r = self.r
        while True:
            self.mode = "climb"
            if self.stick[2] > .3 or self.stick[0] > .3:
                if max(self.at_rung) + 1 < S.LADDER["n"] - 1:
                    yield from self.next_rung()
                    continue
                self.note = "At the top"
            elif self.stick[2] < -.3 or self.stick[0] < -.3:
                if min(self.at_rung) > 2:
                    yield from self.next_rung(way_up=False)
                    continue
                self.note = "At the bottom"
            r.want[:] = 0                                                   # the propellers rest: only its arms hold it
            self.hang_on(self.spot)
            if self.slipped():
                yield from self.lost()
            yield

    def next_rung(self, wave=False, way_up=True):
        """The lower hand lets go, the other arm pulls the body up, and the free hand takes the next rung. Downwards the other way round."""
        r = self.r
        self.mode = "busy"
        if wave:
            self.say("Hello!")
        else:
            self.note = "Climbing"
        k = 0 if self.at_rung[0] <= self.at_rung[1] else 1
        if not way_up and self.at_rung[0] != self.at_rung[1]:
            k = 1 - k
        self.going = 0 if wave else 1 if way_up else -1
        up = self.at_rung[k] if wave else max(self.at_rung) + 1 if way_up else min(self.at_rung) - 1      # the rung to take
        name = "LR"[k]
        x, a = S.LADDER["x"], self.spot.copy()
        b = a.copy() if wave else np.array([x - self.DX, a[1], S.rung(max(up, self.at_rung[1 - k])) - self.HIGH])
        out = lambda place, z: place - .090 * unit(place - self.elbow(place, np.array([a[0], 0, z])))
        p0, p5 = np.array([x, 0, S.rung(self.at_rung[k])]), np.array([x, 0, S.rung(up)])
        clear, below = np.array([-.115, 0, 0]), np.array([0, 0, .08 if way_up else 0])
        r.want[:] = 0
        t0 = r.t
        while r.t < t0 + .4 and (abs(r.bank) > .02 or r.t < t0 + .1):         # hang straight before a hand lets go
            self.hang_on(a)
            yield
        for attempt in range(4):
            # out along the forearm so the open claw clears the bar, up in front of the ladder, and in along the forearm again
            if attempt:
                way = [(0, p5), (.20, p5), (.40, out(p5, b[2])), (.60, p5 + clear - below)]        # missed: back out the way it came in
                a = b
            else:
                way = [(0, p0), (.20, p0), (.38, out(p0, a[2])), (.50, out(p0, a[2]) + (-.05, 0, -.01)), (.62, p0 + clear + (0, 0, .02))]
                if wave:
                    way += [(.95 + .27 * j, np.array([a[0] + .055, 0, a[2] + h])) for j, h in enumerate((.29, .10, .29, .10, .29, .10, .29))]
                way += [(way[-1][0] + .40, p5 + clear - below)]
            t1 = way[-1][0]
            way += [(t1 + .20, out(p5, b[2])), (t1 + .50, p5), (99, p5)]
            last, aim, t0 = t1 + .50, np.zeros(3), r.t
            r.pose(**{name + "_claw": 75})
            self.off_for = [0.0, 0.0]
            while r.t < t0 + last + 1.0:
                t = r.t - t0
                self.hang_on(a + (b - a) * ease(0, 1, (t - .40) / (.80 if way_up else .95)), (1 - k,))
                i = next(j for j in range(len(way)) if way[j + 1][0] > t)
                hand = way[i][1] + (way[i + 1][1] - way[i][1]) * ease(0, 1, (t - way[i][0]) / (way[i + 1][0] - way[i][0]))
                e = r.hand(k) - p5
                if t > last - .25:
                    aim = limit(aim - 10 * e * DT, -.025, .025)                  # nudge the hand onto the bar
                r.follow(k, np.array([hand[0] + aim[0], r.d.xpos[r.arm[k]][1], hand[2] + aim[2]]))
                if t > last - .05 and math.hypot(e[0], e[2]) < .006:
                    break
                if self.gone(1 - k):
                    yield from self.lost()
                yield
            r.pose(**{name + "_claw": 0})
            t0 = r.t
            while r.t < t0 + .28:
                self.hang_on(b, (1 - k,))
                h = r.hand(k)                               # a soft arm: the closing fingers pull the hand to the middle of the bar
                r.follow(k, h + (.3 * (p5 - h) + aim) * (1, 0, 1))
                yield
            self.tries.append((up, k, attempt, self.closed(k), np.round(r.hand(k) - p5 - (0, S.LADDER["y"], 0), 3).tolist(), np.round(aim, 3)[[0, 2]].tolist(), [round(math.degrees(r.at(name + j))) for j in ("_front", "_rear")], [round(math.degrees(b)) for b in (r.tilt, r.bank, r.heading)], round(math.degrees(r.at(name + "_elbow")))))
            if self.closed(k):
                # the arm starts to hold from exactly where it is now, so nothing jerks
                W = turn((0, 1, 0), .06)
                at = b + W @ (0, D.SHOULDER[1] * (1 - 2 * k), 0)
                self.sag[k] = limit((r.d.xpos[r.arm[k]] - at - (r.hand(k) - p5)) * (1, 0, 1), -.07, .07)
                self.share[k] = 0.0
                break
            if self.gone(1 - k):
                yield from self.lost()
            off = limit((p5 - r.hand(k)) * (1, 0, 1), -.015, .015)            # next time, bring the body closer by what was missing
            b = b + 1.5 * off * (np.abs(off) > .006)
        else:
            yield from self.lost()
        self.spot = b
        self.at_rung[k], self.going = up, 0
        if wave:
            yield from self.climb()

    def let_go(self, then=None):
        """The drone swings open until its push goes through the balance point, with both hands and feet still on. Then both claws open together,
        so nothing twists it, and the push throws it backwards off the ladder. It folds into a box as it flies off."""
        r = self.r
        self.mode = "busy"
        if then is None:
            self.say("Letting go")
        r.want[:] = 0
        a = self.spot.copy()
        t0 = r.t
        r.pose(pack=OFF[0])
        while r.t < t0 + .45:
            self.hang_on(a)
            yield
        r.help, self.on_rails, r.roll_up, r.roll_v = {}, False, (0.0, 0.0), 0.0
        r.pose(claw=75)
        hands = []
        for k in (0, 1):                                                            # each claw comes off straight back along its forearm
            bar = self.rung(self.at_rung[k], k)
            hands.append((bar, unit((bar - self.elbow(bar, a)) * (1, 0, 1))))
        self.trim[:] = 0
        self.goal_h = 0.0
        t0, z, begin = r.t, r.p[2], self.level()
        while r.t < t0 + OPEN + .31:                                                       # first pull the open claws clear of the rungs, then push hard
            t = r.t - t0
            for k, (bar, back) in enumerate(hands if t < OPEN + .19 else ()):               # the hands sweep back past the body, one on each side
                r.follow(k, bar - .12 * ease(0, 1, (t - OPEN) / .12) * back - max(0.0, t - OPEN - .12) * np.array([1.5, 0, -1.0]))
            if t >= OPEN + .19:
                r.pose(**D.REST)                     # then up in front of the chest, before the thighs come past
            self.balance(ease(begin, -.55, (t - OFF[2]) / .25), force=D.TOTAL * G * (ease(.2, OFF[1], t / .13) + ease(0, 1.9 - OFF[1], (t - OFF[3]) / .12)))
            yield
        self.hold(r.p + .15 * r.vel, 0.0)                                           # catch itself with the drone still open
        self.goal_v = r.vel.copy()
        t0, spot = r.t, np.array([S.LADDER["x"] - 1.3, r.p[1], z + (.3 if then else .1)])
        while r.t < t0 + .45 or (r.t < t0 + 1.5 and np.abs(r.w).max() > 1.2):
            if r.t > t0 + .3:
                r.pose(**dict(self.LAND, claw=0))
            self.goal_v = .97 * self.goal_v + .03 * limit(2.5 * (spot - r.p), -1.8, 1.8)
            self.goal = r.p + limit(self.goal + self.goal_v * TICK - r.p, -.25, .25)
            self.steer()
            yield
        r.pose(**BOX)
        if then:
            return
        yield from self.go(spot, 0.0, speed=1.6, close=.2, wait=0)
        self.say("Flying")
        yield from self.fly()

    def flip_off(self):
        """Lets go of the ladder, throws itself backwards and up, and turns over while it folds into a box."""
        r = self.r
        self.say("Backflip off the ladder!")
        yield from self.let_go(then="flip")
        self.hold(r.p + .2 * r.vel, 0.0)
        t0 = r.t
        while not r.settled() and r.t < t0 + 1.2:
            self.steer()
            yield
        self.goal_h = r.heading
        t0, lean = r.t, turn((0, 1, 0), -.15)
        while r.vel[2] < 3.0 and r.t < t0 + 1.0:                    # throw itself up and back
            self.face(flat(self.goal_h) @ lean, D.TOTAL * (G + 9.5))
            yield
        yield from self.over(1, -1, 1, -.15)
        self.mode = "busy"
        self.hold(r.p, self.goal_h)
        self.goal_v = r.vel * .5
        yield from self.go(r.p + .3 * r.vel, 0.0, speed=2.4, close=.3, wait=.05, most=1.5)
        self.say("Flying")
        yield from self.fly()

    # ---- combinations
    def over(self, axis, way, turns=1, begin=0.0, slower=1.0):
        """Turns right over in the air, starting from this tilt."""
        r = self.r
        up, line = flat(self.goal_h), np.eye(3)[axis] * way
        total = 2 * math.pi * turns - begin * way
        T = (.66 * turns + .08) * slower
        self.mode = "trick"
        for n in range(int(T / TICK)):
            q, dq, _ = smooth(n * TICK / T)
            a = begin * way + total * q
            self.face(up @ turn(line, a), D.TOTAL * G * .5 * max(0.0, math.cos(a)) + 1, line * dq * total / T, firm=17)
            yield

    def flip_to_wheels(self):
        """A backflip in the air, unfolding on the way down, straight onto its wheels."""
        r = self.r
        self.mode = "busy"
        self.stop()
        yield from self.go((*self.goal[:2], ground(*r.p[:2]) + 1.5), speed=2.4, close=.2, wait=.05)
        yield from self.steady_first(1.5)
        self.goal_h = r.heading                                     # turn over the way it faces now
        self.say("Backflip onto its wheels!")
        self.mode = "trick"
        t0 = r.t
        while r.vel[2] < 2.9 and r.t < t0 + 1:
            self.face(flat(self.goal_h), D.TOTAL * (G + 9.5))
            yield
        yield from self.over(1, -1)
        r.pose(claw=0, **self.LAND)
        self.hold(r.p, self.goal_h)
        self.goal_v = r.vel.copy()
        yield from self.descend(1.7)

    def dive(self):
        """Climbs high, tips over and drops head first, then pulls out just above the floor."""
        r = self.r
        self.mode = "busy"
        self.say("Going up")
        self.stop()
        h = self.goal_h
        ahead = np.array([math.cos(h), math.sin(h), 0])
        floor = max(ground(*(self.goal + k * ahead)[:2]) for k in np.arange(-1, 7, .25))              # it pulls out some metres further on
        yield from self.go((*self.goal[:2], floor + DIVE[0]), speed=4.5, close=.3, wait=.05)
        self.mode = "trick"
        self.say("Dive!")
        level, swing, t0 = 0.0, 0.0, r.t
        while r.p[2] - floor > 1.05 + DIVE[1] * (1.2 - r.vel[2]) + (2.0 - r.vel[2]) ** 2 / 17.5 or r.t < t0 + .5:           # drop until it is only just able to stop
            swing += clip(clip(6 * (1.9 - level), 0, 5.5) - swing, -40 * DT, 40 * DT)
            level += swing * DT
            self.face(flat(h) @ turn((0, 1, 0), level), 5.0, np.array([0, swing, 0]), firm=12)
            yield
        self.say("Pull up!")
        while r.vel[2] < -.4:
            swing += clip(-clip(7 * (level - .1), -2, 8) - swing, -45 * DT, 45 * DT)         # as quickly as the propellers can follow, and gently at the end
            level += swing * DT
            self.face(flat(h) @ turn((0, 1, 0), level), D.TOTAL * (G + 10) * max(0.0, math.cos(level)) + 1, np.array([0, swing, 0]), firm=14)
            yield
        self.mode = "busy"
        self.hold(r.p, h)
        self.goal_v = r.vel.copy()
        yield from self.go(r.p + .5 * r.vel + (0, 0, max(0, floor + 1.4 - r.p[2])), h, speed=2.6, close=.3, wait=.05)
        self.say("Flying")
        yield from self.fly()

    def boost(self, seconds=1.3):
        """Bends forward like a speed skater, so the drone on its back points behind it, and lets the propellers push."""
        r = self.r
        self.mode = "busy"
        self.say("Jet drive!")
        r.pose(pack=108, shoulder=60, elbow=100)                    # arms reaching forwards, clear of the propellers
        r.turn, r.roll = 0.0, 0.0
        t0, yaw, bend = r.t, r.heading, math.radians(48)
        t1, cruise = .45 + seconds, False
        while True:
            t = r.t - t0
            if r.speed > JET_STOP and seconds < 2:                  # faster, and the wheel motors could no longer help it balance
                t1 = min(t1, t + .2)
            r.tip = ease(0, bend, t / .5) if t < t1 else ease(bend, 0, (t - t1 - .1) / STAND_UP)
            force = JET * D.TOTAL * G * clip((t - .4) / .3, 0, 1) * clip((t1 - t) / .2, 0, 1)
            if seconds >= 2:                                        # a long one: up to top speed, then only as much push as the air takes away
                air = (.25 + .045 * r.speed) * r.speed / math.sin(bend + .2)
                force = min(force, max(0.0, air + 2.5 * D.TOTAL * (CRUISE - r.speed)))
                cruise = r.speed > CRUISE - .8
            if .4 < t < t1:
                r.spread(force, np.array([0.0, -.9 * r.w[1], 0.0]), least=0.0, keep=True)
            else:
                r.want[:] = 0
            r.jet = float(r.thrust.sum()) * math.sin(max(0, self.level())) / D.TOTAL
            if cruise and t < t1:                                   # the wheels only balance: they follow the speed, the propellers make it
                r.a, r.v = 0.0, r.v + (r.speed - r.v) * DT / .15
            else:
                r.a = r.jet if .4 < t < t1 else (0.0 if t < t1 + .4 else clip((DRIVE_SPEED - r.v) / .3, -PULL * .7, PULL))
            r.v = clip(r.v + r.a * DT, r.speed - .5, r.speed + .5)
            if seconds >= 2:                                        # in a long one you can steer a little, leaning into the turn
                w = STEER * clip(self.stick[1], -1, 1) if t > .4 else 0.0
                r.roll += clip(clip(-.9 * r.speed * w / G, -.11, .11) - r.roll, -.4 * DT, .4 * DT)
                r.turn += clip(w - r.turn, -.8 * DT, .8 * DT)
                yaw = r.heading + clip(wrap(yaw + r.turn * DT - r.heading), -.2, .2)
            r.yaw = yaw
            if t > t1 + .1:                                          # closes gently: the drone is a fifth of its weight
                r.pose(pack=ease(108, 0, (t - t1 - .1) / STAND_UP), **D.REST)
            r.ride()
            if self.toppled():
                r.jet = 0.0
                yield from self.fell()
            if t > t1 + STAND_UP + .2 and abs(r.v) < DRIVE_SPEED + .3:
                break
            yield
        r.jet = r.tip = 0.0
        self.say("On two wheels")
        yield from self.drive()
