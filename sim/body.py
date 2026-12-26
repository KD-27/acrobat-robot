"""The robot's body: joints, propellers, senses, and the reflexes that use them.

Nothing moves the robot except its motors and propellers, within the limits in design.py, plus gravity, contact and air.
Each leg is treated as one springy stick from hip to axle, as in Daredevil. In the air, everything is steered from the
drone pack: it is the part that pushes, and the body hangs from it.
"""
import math
import os
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("SHIM_MCCOMPAT", "0x800000001")    # draw with the NVIDIA chip on laptops with two

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import build_scene as S  # noqa: E402
import design as D  # noqa: E402

G, DT, EVERY = 9.81, 0.002, 2       # control step (s), and physics steps in it
M = S.MASS
LEGS = 2 * (M["thigh"] + M["shin"] + M["wheel"])
SPRUNG = D.TOTAL - 2 * M["wheel"] - M["shin"]
TURN_SHARE, TURN_MOST = .3, .15     # turning left or right always gets this share of what it asks, up to so many Nm
LEVEL, STEADY = 260.0, 42.0         # how firmly it holds its bank, and how much it damps wobble
ARMS = ("shoulder", "elbow", "claw")
FIRM = dict(hip=(110, 3.2), knee=(110, 3.2), shoulder=(90, 2.2), elbow=(70, 1.6), claw=(9, .12), pack=(420, 12))    # stiffness, damping
QUICK = dict(hip=14., knee=16., shoulder=9., elbow=10., claw=9., pack=7.)       # rad/s, how fast each joint is asked to move
UP = np.array([0., 0., 1.])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clip(x, a, b):
    return a if x < a else b if x > b else x


def limit(v, a, b):
    """np.clip, several times faster for a few numbers."""
    return np.minimum(np.maximum(v, a), b)


def lqr(l, mb, c, ib):
    """Best balance gains for a leg of length l under a body of mass mb, whose balance point is c above the hips.
    State: place, lean of the leg, tilt of the body, and their speeds. Inputs: wheel torque, hip torque."""
    r, mw, ml = D.WHEEL_R, 2 * M["wheel"], 2 * (M["thigh"] + M["shin"])
    iw = 2 * (.5 * M["wheel"] * r * r + .001)
    il, a = ml * (l * l / 12 + .003), .6 * l
    J = np.array([[mw + ml + mb + iw / r ** 2, ml * a + mb * l, mb * c],
                  [ml * a + mb * l, ml * a * a + il + mb * l * l, mb * l * c],
                  [mb * c, mb * l * c, mb * c * c + ib]])
    K = np.diag([0, G * (ml * a + mb * l), G * mb * c])
    U = np.array([[1 / r, 0], [-1, 1], [0, -1]])
    Ji = np.linalg.inv(J)
    E = np.zeros((8, 8))
    E[:3, 3:6], E[3:6, :3], E[3:6, 6:] = np.eye(3), Ji @ K, Ji @ U
    X = np.eye(8) + E * DT + E @ E * DT ** 2 / 2 + E @ E @ E * DT ** 3 / 6
    Ad, Bd = X[:6, :6], X[:6, 6:]
    Q, R = np.diag([30, 25, 160, 14, 2.5, 4.0]) * DT, np.diag([1.0, .35]) * DT
    P = Q.copy()
    for _ in range(3000):
        F = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        P = Q + Ad.T @ P @ (Ad - Bd @ F)
    return F


class Wind:
    """A steady breeze with gusts."""

    def __init__(self, steady=(0, 0, 0), gust=0.0, seconds=1.0, seed=0):
        self.steady, self.gust, self.tau = np.array(steady, float), gust, seconds
        self.now, self.rng = np.zeros(3), np.random.default_rng(seed)

    def step(self, dt):
        if self.gust:
            self.now += -self.now * dt / self.tau + self.gust * math.sqrt(2 * dt / self.tau) * self.rng.normal(size=3) * (1, 1, .4)
        return self.steady + self.now


class Robot:
    def __init__(self, wind=None, seed=None, vary=0.0):
        """`vary` 1 changes weight, balance, motor strength, grip and senses at random by realistic amounts."""
        self.m = m = mujoco.MjModel.from_xml_string(S.xml())
        rng = self.rng = np.random.default_rng(seed)
        self.body, self.pack = m.body("body").id, m.body("pack").id
        self.strength = 1 + vary * rng.uniform(-.08, .08, 4)
        self.lag = D.MOTOR_LAG * (1 + vary * rng.uniform(-.25, .25))
        self.tilt_off, self.gyro_noise = vary * math.radians(rng.normal(0, .3)), vary * .01
        if vary:
            m.body_mass[self.body] *= 1 + vary * rng.uniform(-.08, .08)
            m.body_ipos[self.body] += vary * rng.uniform(-.004, .004, 3)
            for n in "LR":
                m.geom(n + "_tyre").friction[0] = rng.uniform(.8, 1.15)
        self.d = mujoco.MjData(m)
        mujoco.mj_setConst(m, self.d)
        self.wind = wind or Wind()
        self.q = {n: m.joint(n).qposadr[0] for n in S.MOTORS}
        self.dof = {n: m.joint(n).dofadr[0] for n in S.MOTORS}
        self.act = {n: m.actuator(n).id for n in S.MOTORS}
        self.hinge = {n: m.joint(n).id for n in S.MOTORS}
        each = lambda *names: [(n, self.act[n], self.q[n], self.dof[n]) for n in names]
        self.motors = {n: (n.split("_")[-1], each(n)) for n in S.MOTORS} | {n + "_claw": ("claw", each(n + "_front", n + "_rear")) for n in "LR"}
        self.lift = [m.actuator(r[0]).id for r in S.ROTORS]
        self.spots = np.array([m.site(r[0]).pos for r in S.ROTORS])         # the propellers, in the pack's own frame
        self.tyre = [m.geom(f"{n}_tyre").id for n in "LR"]
        self.grip = [m.site(f"{n}_grip").id for n in "LR"]
        self.arm = [m.body(f"{n}_upper").id for n in "LR"]
        inside = [m.body(g_body).name for g_body in m.geom_bodyid]
        self.own = [i for i in range(m.nbody) if m.body_rootid[i] == self.body]             # its own parts, not the moving things round it
        self.mine = {g for g in range(m.ngeom) if m.body_rootid[m.geom_bodyid[g]] == self.body}
        self.discs = [g for g in range(m.ngeom) if inside[g] == "pack" and m.geom_contype[g] and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER and m.geom_size[g][0] > .1]
        self.limbs = [g for g in range(m.ngeom) if g in self.mine and inside[g] != "pack" and m.geom_contype[g]]
        self.blades = [m.geom(f"{r[0]}_blade").id for r in S.ROTORS]
        self.flat = m.geom_quat[self.blades].copy()                         # how each drawn propeller lies before it turns
        self.legq = [[self.q[f"{n}_{j}"] for j in ("hip", "knee", "roll")] for n in "LR"]
        self.legv = [[self.dof[f"{n}_{j}"] for j in ("hip", "knee", "roll")] for n in "LR"]
        self.claw_geoms = [{g for g in range(m.ngeom) if m.geom_contype[g] == 12 and m.body(m.geom_bodyid[g]).name.startswith(n)} for n in "LR"]
        self.rungs = {g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("rung")}
        self.hard = {g for g in range(m.ngeom) if m.geom_contype[g] & 2 and g not in self.tyre}
        self.motor_dof, self.motor_act = np.array([self.dof[n] for n in S.MOTORS]), np.array([self.act[n] for n in S.MOTORS])
        self.most = np.array([S.LIMIT[n.split("_")[-1]] for n in S.MOTORS], float)
        self.top = np.array([D.TOP_SPEED[n.split("_")[-1]] for n in S.MOTORS], float)
        self._f = np.zeros(6)
        self.reset()

    # ---- where everything starts
    def reset(self, x=0.0, y=0.0, z=0.0, yaw=0.0, v=0.0, leg=D.LEG, box=False):
        d = self.d
        mujoco.mj_resetData(self.m, d)
        k = 2 * math.acos(leg / (2 * D.LINK))
        rad = math.radians
        self.goal = {f"{n}_{j}": rad(D.REST.get(j, 0)) for n in "LR" for j in ARMS}
        self.goal.update({f"{n}_{j}": a for n in "LR" for j, a in (("hip", -k / 2), ("knee", k))}, pack=0.0)
        if box:
            self.goal = {n: rad(D.BOX[n.split("_")[-1]]) for n in self.goal}
        self.target, self.goal_v = dict(self.goal), dict.fromkeys(self.goal, 0.0)
        for n, a in self.goal.items():
            for j in ((n,) if "claw" not in n else (n[0] + "_front", n[0] + "_rear")):
                d.qpos[self.q[j]] = a
        tip = math.pi / 2 if box else 0.0
        q = np.zeros(4)
        mujoco.mju_mulQuat(q, np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]), np.array([math.cos(tip / 2), 0, math.sin(tip / 2), 0]))
        d.qpos[:3], d.qpos[3:7] = (x, y, z + (.18 if box else leg + D.WHEEL_R)), q
        d.qvel[:2] = v * math.cos(yaw), v * math.sin(yaw)
        for a in self.legv:
            d.qvel[a[2]] = v / D.WHEEL_R
        self.want, self.thrust, self.angle, self.shove = np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(3)
        self.v, self.a, self.yaw, self.turn, self.leg, self.roll, self.roll_v, self.tip = v, 0.0, yaw, 0.0, leg, 0.0, 0.0, 0.0
        self.slip, self.air, self.turned = 0.0, 0.0, 0.0
        self.press = [30.0, 30.0]               # smoothed load on each wheel
        self.stiff, self.soft, self.kick, self.touch = 700.0, 48.0, 0.0, None
        self.leg_pose = box                     # True: legs hold a pose. False: they are ridden
        self.bumped, self.t, self.count, self.shape = set(), 0.0, 0, None
        self.claw_load = [0.0, 0.0]
        self.jet = 0.0                          # push of the propellers along the floor, m/s2
        self.roll_up = (0.0, 0.0)               # torque of the wheels while the legs hold a pose, to roll up a wall
        self.roll_v = 0.0                       # rad/s, how fast those wheels should turn
        self.help = {}                          # extra torque for joints that carry the weight
        self.heading = yaw
        mujoco.mj_forward(self.m, d)
        self.weigh()
        self.sense()

    # ---- feeling
    def weigh(self):
        """Balance point and inertia of the whole robot (seen from the pack) and of the part above the hips."""
        m, d = self.m, self.d
        R, base, com = d.xmat[self.pack].reshape(3, 3), d.xpos[self.pack], d.subtree_com[self.body]
        self.com = R.T @ (com - base)
        own = self.own
        r, w = d.xipos[own] - com, m.body_mass[own]
        A = d.ximat[own].reshape(-1, 3, 3)
        I = np.einsum("nij,nj,nkj->ik", A, m.body_inertia[own], A) + np.einsum("n,n->", w, (r * r).sum(1)) * np.eye(3) - (r * w[:, None]).T @ r
        self.I = R.T @ I @ R
        x, y = (self.spots[:, :2] - self.com[:2]).T
        self.mix = np.linalg.inv(np.array([np.ones(4), y, -x, -np.array(S.SPIN) * D.TORQUE_PER_THRUST]))
        up = [i for i in self.own if not any(k in m.body(i).name for k in ("thigh", "shin", "wheel"))] if not hasattr(self, "_up") else self._up
        self._up = up
        self.mb = float(m.body_mass[up].sum())
        c = d.xmat[self.body].reshape(3, 3).T @ (m.body_mass[up] @ d.xipos[up] / self.mb - d.xpos[self.body])
        self.cx, self.cz = float(c[0]), float(c[2])
        if not hasattr(self, "gains"):
            r = d.xipos[up] - m.body_mass[up] @ d.xipos[up] / self.mb
            ib = float((m.body_mass[up] * (r[:, 0] ** 2 + r[:, 2] ** 2)).sum() + .01)
            self.lengths = np.linspace(D.LEG_MIN, D.LEG_MAX, 6)
            self.gains = [lqr(l, self.mb, math.hypot(self.cx, self.cz), ib).tolist() for l in self.lengths]

    def sense(self):
        """Plain numbers where it matters: this runs 500 times a second and has to leave time for drawing."""
        d = self.d
        mujoco.mj_subtreeVel(self.m, d)
        self.p, self.vel = d.subtree_com[self.body].copy(), d.subtree_linvel[self.body].copy()
        self.R = d.xmat[self.pack].reshape(3, 3).copy()             # the pack: x ahead, y left, z the way it pushes
        self.x, self.y, self.z = self.R.T
        self.w = d.xmat[self.pack].reshape(3, 3).T @ d.cvel[self.pack][:3] + self.gyro_noise * self.rng.normal(size=3)
        R, qv = d.xmat[self.body].tolist(), d.qvel.tolist()
        w = qv[3:6]
        if abs(R[7]) < .8:
            up = R[8] > 0 if abs(R[8]) > .25 or self.leg_pose else True
            if self.leg_pose:                                       # lying forwards: the shoulders lead
                h = math.atan2(self.x[1], self.x[0]) if abs(self.x[2]) < .9 else self.heading
            else:
                f = 1 if up else -1
                h = math.atan2(f * R[3], f * R[0])
            self.heading = h
        c, s = math.cos(self.heading), math.sin(self.heading)
        self.tilt = math.atan2(c * R[2] + s * R[5], R[8]) + self.tilt_off      # body leaning forwards
        self.bank = math.asin(clip(R[7], -1, 1))
        self.turn_v = R[6] * w[0] + R[7] * w[1] + R[8] * w[2]
        self.tilt_v, self.bank_v = w[1] - self.turn_v * R[7], w[0] - self.turn_v * R[6]
        q = d.qpos.tolist()
        self.l, self.lv, self.swing, self.swing_v, self.half, spin = [], [], [], [], [], 0.0
        for a, b in zip(self.legq, self.legv):
            half = q[a[1]] / 2
            self.half.append(half)
            self.l.append(2 * D.LINK * math.cos(half))
            self.lv.append(-D.LINK * math.sin(half) * qv[b[1]])
            self.swing.append(q[a[0]] + half)
            self.swing_v.append(qv[b[0]] + qv[b[1]] / 2)
            spin += (qv[b[0]] + qv[b[1]] + qv[b[2]]) / 2
        self.lm, self.lmv = sum(self.l) / 2, sum(self.lv) / 2
        self.lean, self.lean_v = self.tilt + sum(self.swing) / 2, self.tilt_v + sum(self.swing_v) / 2
        self.speed = D.WHEEL_R * (spin + w[1])
        self.load, self.claw_load, self.bumped, self.held = [0.0, 0.0], [0.0, 0.0], set(), [None, None]
        self.clash = None                       # two of its own parts that touch
        for i in range(d.ncon):
            a, b = d.contact[i].geom.tolist()
            if a in self.mine and b in self.mine:
                self.clash = tuple(self.m.body(self.m.geom_bodyid[g]).name for g in (a, b))
                continue
            for g, o in ((a, b), (b, a)):
                if g in self.tyre:
                    mujoco.mj_contactForce(self.m, d, i, self._f)
                    self.load[self.tyre.index(g)] += float(self._f[0])
                elif g in self.hard:
                    self.bumped.add(self.m.body(self.m.geom_bodyid[g]).name)
                elif o in self.rungs:
                    k = 0 if g in self.claw_geoms[0] else 1
                    mujoco.mj_contactForce(self.m, d, i, self._f)
                    self.claw_load[k] += float(self._f[0])
                    self.held[k] = o
        self.weight = self.load[0] + self.load[1]
        self.press = [a + .15 * (b - a) for a, b in zip(self.press, self.load)]
        self.air = 0.0 if self.weight > 5 else self.air + DT
        self.turned += self.tilt_v * DT

    @property
    def flying(self):
        return self.air > .012

    def at(self, name):
        return self.d.qpos[self.q[name]]

    # ---- joints that hold a pose
    def pose(self, legs=None, now=False, **k):
        """Asks joints for new angles in degrees: hip, knee, shoulder, elbow, claw for both sides, or L_hip, and pack."""
        for n, a in k.items():
            for full in ((n,) if n in self.target else ("L_" + n, "R_" + n)):
                self.target[full] = math.radians(a)
                if now:
                    self.goal[full] = math.radians(a)

    def settled(self, close=.12, names=None):
        return all(abs(self.goal[n] - self.target[n]) < .01 and (n.endswith("claw") or abs(self.at(n) - self.target[n]) < close)
                   for n in names or self.target if self.leg_pose or n[2:] not in ("hip", "knee"))

    def _hold(self):
        d, u = self.d, self.d.ctrl
        q, qv = d.qpos.tolist(), d.qvel.tolist()
        for n, want in self.target.items():
            j, names = self.motors[n]
            if j in ("hip", "knee") and not self.leg_pose:
                self.goal[n] = q[self.q[n]]                 # start from here when the legs are posed again
                self.goal_v[n] = 0.0
                continue
            # move towards the target: speed up, cruise, slow down
            left, top = want - self.goal[n], QUICK[j]
            v = clip(math.copysign(min(top, math.sqrt(2 * top * 7 * abs(left))), left), self.goal_v[n] - top * 9 * DT, self.goal_v[n] + top * 9 * DT)
            if abs(left) <= abs(v) * DT or abs(left) < 1e-4:
                self.goal[n], v = want, 0.0
            else:
                self.goal[n] += v * DT
            self.goal_v[n] = v
            kp, kd = FIRM[j]
            for name, act, at, dof in names:
                u[act] = kp * (self.goal[n] - q[at]) + kd * (v - qv[dof]) + self.help.get(name, 0.0)
        if self.leg_pose:
            for v, name, turn in zip(self.legv, ("L_roll", "R_roll"), self.roll_up):
                u[self.act[name]] = turn + .02 * (self.roll_v - d.qvel[v[2]])

    def follow(self, side, place, shoulder=None, frame=None):
        """Points one arm at a bar (which runs sideways) at this place, right away. By default from where the shoulder really is now."""
        n, d = "LR"[side], self.d
        (a0, a1, a2), (b0, b1, b2), (c0, c1, c2) = (d.xmat[self.body].reshape(3, 3) if frame is None else frame).tolist()
        x, _, z = (place - (d.xpos[self.arm[side]] if shoulder is None else shoulder)).tolist()
        y = -(a1 * x + c1 * z) / b1                         # an arm only swings in its own plane, so take the bar where it crosses that
        v = a0 * x + b0 * y + c0 * z, 0, a2 * x + b2 * y + c2 * z
        a, b = D.UPPER, D.HAND
        far = clip(math.hypot(v[0], v[2]), .055, a + b - .004)
        e = math.acos(clip((far * far - a * a - b * b) / (2 * a * b), -1, 1))
        s = math.atan2(v[0], -v[2]) - math.atan2(b * math.sin(e), a + b * math.cos(e))
        s = (s + 2.2) % (2 * math.pi) - 2.2
        for j, q in (("shoulder", s), ("elbow", e)):
            full = f"{n}_{j}"
            self.goal_v[full], self.target[full], self.goal[full] = 0.0, q, q
        return a + b - math.hypot(v[0], v[2])               # how much reach is left

    def carry(self, side, force):
        """Lets an arm carry: extra torque so that its hand pulls on the bar with this force (world, N)."""
        n = "LR"[side]
        d, (fx, fy, fz) = self.d, force.tolist()
        hx, hy, hz = d.site_xpos[self.grip[side]].tolist()
        for j in ("shoulder", "elbow"):                     # torque = axis . (lever x force)
            i = self.hinge[f"{n}_{j}"]
            (ax, ay, az), (px, py, pz) = d.xaxis[i].tolist(), d.xanchor[i].tolist()
            x, y, z = hx - px, hy - py, hz - pz
            self.help[f"{n}_{j}"] = ax * (y * fz - z * fy) + ay * (z * fx - x * fz) + az * (x * fy - y * fx)

    def hand(self, side):
        return self.d.site_xpos[self.grip[side]].copy()

    # ---- legs that ride
    def pull(self, push, hip, wheel):
        """push: force along each leg. hip: swings each leg. wheel: drives it."""
        for n, p, h, w, half, load in zip("LR", push, hip, wheel, self.half, self.press):
            grip = min(D.WHEEL, .85 * load * D.WHEEL_R + .10)       # more would only spin the wheel
            w = clip(w, -grip, grip)
            u = self.d.ctrl
            u[self.act[n + "_hip"]] = clip(h, -D.HIP, D.HIP)
            u[self.act[n + "_knee"]] = clip(-p * D.LINK * math.sin(half) + (h + w) / 2, -D.KNEE, D.KNEE)
            u[self.act[n + "_roll"]] = clip(w, -grip, grip)

    def posture(self, tip):
        """Lean of the legs that keeps the balance point over the wheels when the body is tipped forwards by `tip`,
        and how far the body's own balance point is then ahead of the hips."""
        x = self.cx * math.cos(tip) + self.cz * math.sin(tip)
        ml = 2 * (M["thigh"] + M["shin"])
        l = clip(self.lm, D.LEG_MIN, D.LEG_MAX)
        return math.asin(clip(-self.mb * x / ((self.mb + .6 * ml) * l), -.95, .95)), x

    def ride(self, push=None):
        """Balance, drive, steer and lean. Orders: v, a, yaw, turn, leg, roll, tip."""
        l = clip(self.lm, D.LEG_MIN, D.LEG_MAX)
        f = (l - D.LEG_MIN) / (self.lengths[1] - self.lengths[0])
        i = min(int(f), len(self.lengths) - 2)
        f -= i
        self.slip = clip(self.slip + DT * (self.speed - self.v), -.2, .2)
        # upright means: the balance point of the body is over the hips
        rest, x0 = self.posture(self.tip - math.atan2(self.cx, self.cz))
        level = self.tip - math.atan2(self.cx, self.cz)
        lean = math.atan((self.a - self.jet) / G) * .9              # what the propellers push needs no leaning
        fling = 1 + .6 * self.turn_v ** 2 * (l + self.cz) / G        # turning fast throws it outwards: hold on harder
        x = (self.slip, fling * (self.lean - lean - rest), fling * (self.tilt - level), self.speed - self.v, self.lean_v, self.tilt_v)
        wheel, hip = (-sum(((1 - f) * a + f * b) * c for a, b, c in zip(A, B, x)) for A, B in zip(self.gains[i], self.gains[i + 1]))
        wheel += D.TOTAL * self.a * D.WHEEL_R
        hip += self.mb * G * x0 - self.kick
        if self.weight < 2:                     # no floor to push against: do not let the wheels run away
            wheel = .05 * (self.v - self.speed)
        held = clip(float(self.thrust @ np.ones(4)) * self.z[2], 0, .95 * D.TOTAL * G) / 2           # what the propellers carry
        up = SPRUNG * G / 2 / max(.6, math.cos(self.lean) * math.cos(self.bank)) - held
        lift = up + (self.stiff * (self.leg - self.lm) - self.soft * self.lmv if push is None else push)
        high = l + self.cz + D.WHEEL_R
        fast = self.speed + 2 * high * self.lean_v               # swinging the body forwards or back while turning throws it sideways too
        shift = SPRUNG * high * (G * math.sin(self.bank) + fast * self.turn_v * math.cos(self.bank)) / D.TRACK
        side = LEVEL * (self.roll - self.bank) + STEADY * (self.roll_v - self.bank_v) - shift
        side = clip(side, -.92 * abs(lift), .92 * abs(lift))
        steer = 3.0 * clip(wrap(self.yaw - self.heading), -.5, .5) + .75 * (self.turn - self.turn_v)
        steer -= side * math.sin(self.lean) * D.WHEEL_R          # a slanted leg that pushes harder also shoves its wheel along the floor
        wheel = clip(wheel, -2 * D.WHEEL, 2 * D.WHEEL)
        room = D.WHEEL - abs(wheel) / 2                         # balance comes first, turning gets what the wheel motors have left
        steer = clip(steer, -room, room)
        split = -30 * (self.swing[0] - self.swing[1]) - 1.6 * (self.swing_v[0] - self.swing_v[1])
        self.pull((max(0, lift + side), max(0, lift - side)), (hip / 2 + split, hip / 2 - split), (wheel / 2 - steer, wheel / 2 + steer))

    # ---- propellers
    def spread(self, force, torque, least=None, keep=False):
        """Shares a push and a twist between the propellers. Tilt comes first, then lift, then turning."""
        lo, hi = D.THRUST_IDLE if least is None else least, D.THRUST_MAX
        T = self.mix @ np.array([force, torque[0], torque[1], torque[2]])
        all4 = T.tolist()
        if lo <= min(all4) and max(all4) <= hi:
            pass
        elif keep:
            # holding on: never push harder than asked, that would lift the claws off. First less turning, then less of everything
            for part in (np.array([0, 0, .3 * torque[2]]), np.zeros(3)):
                twist = np.array([torque[0], torque[1], part[2]])
                T = self.mix @ np.array([force, *twist])
                if T.min() >= lo and T.max() <= hi:
                    break
            even = force / 4
            most = max((even - lo) / max(1e-6, even - T.min()), 0) if T.min() < lo else 1.0
            T = even + (T - even) * min(1.0, most, (hi - even) / max(1e-6, T.max() - even))
        else:
            # turning left or right gets what is left over, and always a small share: without it a fast flip starts to twist,
            # and with too much of it the robot tips over while it stops a fast turn
            least_turn = clip(TURN_SHARE * torque[2], -TURN_MOST, TURN_MOST)
            T = self.mix @ np.array([force, torque[0], torque[1], least_turn])
            T += max(0, lo - T.min())
            T -= max(0, T.max() - hi)
            more, room = self.mix[:, 3] * (torque[2] - least_turn), 1.0
            for a, b in zip(T.tolist(), more.tolist()):
                room = min(room, max(0.0, (hi - a) / b if b > 1e-9 else (a - lo) / -b if b < -1e-9 else 1.0))
            T = T + room * more
        # it knows how slowly its motors answer, so it asks for a little more change than it needs
        self.want = limit(self.thrust + 1.7 * (limit(T, lo, hi) - self.thrust), 0, hi)

    # ---- time
    def step(self):
        """One control step: 2 ms."""
        d = self.d
        self._hold()
        self.thrust += (limit(self.want, 0, D.THRUST_MAX) * self.strength - self.thrust) * DT / self.lag
        d.ctrl[self.lift] = self.thrust
        air = d.subtree_linvel[self.body] - self.wind.step(DT)
        d.xfrc_applied[self.body, :3] = -(.25 + .045 * math.sqrt(air @ air)) * air + self.shove      # drag of the whole robot
        w = d.qvel[self.motor_dof] / self.top * 2                   # a motor that already spins fast has less left to push with, but can still brake
        d.ctrl[self.motor_act] = limit(d.ctrl[self.motor_act], -self.most * limit(2 + w, 0, 1), self.most * limit(2 - w, 0, 1))
        for _ in range(EVERY):
            mujoco.mj_step(self.m, d)
        self.t += DT
        self.count += 1
        if self.count % 10 == 0:
            shape = [round(self.at(n), 2) for n in ("pack", "L_hip", "L_knee", "R_hip", "R_knee", "L_shoulder", "R_shoulder", "L_elbow", "R_elbow")]
            if shape != self.shape:
                self.shape = shape
                self.weigh()
        self.sense()

    def gap(self):
        """The smallest distance between a propeller and its own arms, legs or body (m, at most .1), and which part that is."""
        m, at, best, part = self.m, self.d.geom_xpos, .1, ""
        apart = np.linalg.norm(at[self.discs][:, None] - at[self.limbs][None], axis=2) - m.geom_rbound[self.discs][:, None] - m.geom_rbound[self.limbs][None]
        for i, j in np.argwhere(apart < .1).tolist():               # measuring exactly is slow, so only what could be close
            if apart[i, j] < best:
                q = mujoco.mj_geomDistance(m, self.d, self.discs[i], self.limbs[j], best, None)
                if q < best:
                    best, part = q, m.body(m.geom_bodyid[self.limbs[j]]).name
        return best, part

    def pose_blades(self, dt):
        """Turns the drawn propellers. Only for the picture."""
        self.angle += np.array(S.SPIN) * np.sqrt(np.maximum(0, self.thrust)) * 23 * dt
        for a, g, q in zip(self.angle, self.blades, self.flat):
            mujoco.mju_mulQuat(self.m.geom_quat[g], np.array([math.cos(a / 2), 0, 0, math.sin(a / 2)]), q)
        self.m.mat_rgba[self.m.material("blur").id][3] = .28 * min(1, self.thrust.mean() / 5)


if __name__ == "__main__":
    import time
    r = Robot()
    print("above the hips", round(r.mb, 2), "kg, balance point", round(r.cx, 3), round(r.cz, 3))
    print("gains", np.round(r.gains[3], 1).tolist())
    t0 = time.perf_counter()
    for k in range(4000):
        r.ride()
        r.step()
        if k % 400 == 0 or r.bumped:
            print(f"{r.t:5.2f} tilt {math.degrees(r.tilt):6.1f} lean {math.degrees(r.lean):6.1f} v {r.speed:5.2f} x {r.p[0]:6.3f} leg {r.lm:.3f} load {r.weight:5.1f} bumped {r.bumped}")
        if r.bumped:
            break
    print("speed", round(r.t / (time.perf_counter() - t0), 1), "times real time")
