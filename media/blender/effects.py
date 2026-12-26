"""Light trails, embers, sparks and confetti. Each is one mesh that is worked out again for every picture."""
import math

import bpy
import numpy as np

import scene as S


class Cloud:
    """Many small flat pieces in one mesh."""

    def __init__(self, name, count, mat, colours=None):
        self.n = count
        me = bpy.data.meshes.new(name)
        me.from_pydata([(0, 0, 0)] * (4 * count), [], [(4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3) for i in range(count)])
        me.materials.append(mat)
        if colours is not None:
            a = me.color_attributes.new("colour", "FLOAT_COLOR", "POINT")
            a.data.foreach_set("color", np.repeat(np.c_[colours, np.ones(count)], 4, 0).astype(np.float32).ravel())
        self.o = S.link(bpy.data.objects.new(name, me))
        self.o.visible_shadow = False

    def place(self, centre, a, b, show):
        """centre, and two half edges per piece. Pieces that do not show shrink to nothing."""
        a, b = a * show[:, None], b * show[:, None]
        v = np.stack([centre - a - b, centre + a - b, centre + a + b, centre - a + b], 1)
        me = self.o.data
        me.vertices.foreach_set("co", v.astype(np.float32).ravel())
        me.update()
        self.o.hide_render = not show.any()


class Trail:
    """A thin glowing ribbon behind one point of the robot."""
    LONG, TIME = 40, .55

    def __init__(self, name, mat):
        n = self.LONG
        me = bpy.data.meshes.new(name)
        me.from_pydata([(0, 0, 0)] * (3 * n), [], [(3 * i + j, 3 * i + (j + 1) % 3, 3 * i + 3 + (j + 1) % 3, 3 * i + 3 + j) for i in range(n - 1) for j in range(3)])
        me.materials.append(mat)
        me.attributes.new("fade", "FLOAT", "POINT")
        self.o = S.link(bpy.data.objects.new(name, me))
        self.o.visible_shadow = False

    def follow(self, p, fast):
        """p: places from old to new, fast: 0 to 1 at each of them."""
        n = self.LONG
        way = np.gradient(p, axis=0)
        way /= np.maximum(1e-6, np.linalg.norm(way, axis=1, keepdims=True))
        side = np.cross(way, (0, 0, 1.0))
        side /= np.maximum(1e-6, np.linalg.norm(side, axis=1, keepdims=True))
        up = np.cross(side, way)
        age = np.linspace(0, 1, n)
        thick = (.0025 + .0085 * age)[:, None]
        v = np.stack([p + thick * (math.cos(q) * side + math.sin(q) * up) for q in (0, 2.09, 4.19)], 1)
        me = self.o.data
        me.vertices.foreach_set("co", v.astype(np.float32).ravel())
        me.attributes["fade"].data.foreach_set("value", np.repeat(np.clip(age ** 1.4 * fast, 0, 1), 3).astype(np.float32))
        me.update()
        self.o.hide_render = float(fast.max()) < .03


def matrices(q):
    w, x, y, z = q.T
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                     2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)


class Effects:
    def __init__(self, w, run):
        self.w, self.run, d, M = w, run, w["d"], w["M"]
        k = d["parts"].index("pack")
        R, at = matrices(run["quat"][:, k].astype(float)), run["pos"][:, k].astype(float)
        out = d["disc"] * .72
        self.tips = [at + R @ np.array([(b["pos"][0]), b["pos"][1] + math.copysign(out, b["pos"][1]), b["pos"][2]]) for b in (d["blades"][2], d["blades"][3])]
        self.speed = [np.linalg.norm(np.gradient(t, run["t"], axis=0), axis=1) for t in self.tips]
        self.trails = [Trail("trail_l", M["trail_l"]), Trail("trail_r", M["trail_r"])]
        r = np.random.default_rng(4)
        self.r = r.random((1800, 8))
        self.embers = Cloud("embers", 220, M["spark"])
        self.sparks = Cloud("sparks", 640, M["spark"])
        colours = np.array([(1, .16, .01), (.02, .45, 1), (.95, .95, 1), (1, .62, .03), (.03, .9, .35)])
        self.confetti = Cloud("confetti", 420, M["confetti"], colours[r.integers(0, 5, 420)])
        self.finish = run["t"][np.argmax(run["step"] >= len(d["names"]) - 1)]
        jet = [n for n in d["notes"] if n[1] == "Jet drive!"][0][0]
        self.jet = jet + .45, jet + 5.6

    def at(self, t):
        """Everything as it is at this moment of the run."""
        run, u = self.run, self.r
        for tip, speed, trail in zip(self.tips, self.speed, self.trails):
            when = np.clip(np.linspace(t - Trail.TIME, t, Trail.LONG), 0, run["t"][-1])
            p = np.stack([np.interp(when, run["t"], tip[:, i]) for i in range(3)], 1)
            trail.follow(p, np.clip((np.interp(when, run["t"], speed) - 2.6) / 3.0, 0, 1))
        # embers rise from the lava
        x0, x1 = self.w["d"]["lava"]
        n = self.embers.n
        q = u[:n]
        life = 1.6 + 2.2 * q[:, 0]
        s = (t / life + q[:, 1]) % 1
        c = np.stack([x0 + (x1 - x0) * q[:, 2] + .25 * np.sin(5 * s + 9 * q[:, 3]), (q[:, 4] - .5) * S.WIDE + .25 * np.cos(4 * s + 9 * q[:, 5]), 2.6 * s * (.4 + q[:, 6])], 1)
        size = .0055 * (1 - s) * (.4 + q[:, 7])
        self.embers.place(c, np.outer(size, (1, 0, .3)), np.outer(size, (0, .5, 1)), np.ones(n))
        # sparks fly off the wheels in the jet drive
        n = self.sparks.n
        q = u[n:2 * n]
        born = self.jet[0] + (self.jet[1] - self.jet[0]) * q[:, 0]
        age = t - born
        alive = (age > 0) & (age < .15 + .45 * q[:, 1])
        c, v = np.zeros((n, 3)), np.zeros((n, 3))
        if alive.any():
            for i in range(3):
                wheel = np.where(q[:, 2] < .5, np.interp(born, run["t"], run["wheel"][:, 0, i]), np.interp(born, run["t"], run["wheel"][:, 1, i]))
                c[:, i] = wheel
            go = np.interp(born, run["t"], run["vel"][:, 0])
            v = np.stack([go * (.15 + .4 * q[:, 3]), (q[:, 4] - .5) * 2.4, .6 + 2.0 * q[:, 5]], 1)
            c[:, 2] = .02
            a = age[:, None]
            c = c + v * a
            c[:, 2] -= 4.9 * age ** 2
            v[:, 2] -= 9.81 * age
            alive &= c[:, 2] > 0
        way = v / np.maximum(1e-6, np.linalg.norm(v, axis=1, keepdims=True))
        self.sparks.place(c, way * .020, np.cross(way, (0, 1, 0.2)) * .002, alive.astype(float))
        # confetti at the finish
        n = self.confetti.n
        q = u[-n:]
        age = t - self.finish - .15 - .5 * q[:, 0]
        alive = (age > 0).astype(float)
        a = np.maximum(age, 0)
        side = np.where(q[:, 1] < .5, -1.0, 1.0)
        drag = (1 - np.exp(-2.2 * a)) / 2.2
        end = self.w["d"]["end"]
        c = np.stack([end - .2 + 1.4 * (q[:, 2] - .5) + drag * 5.0 * (q[:, 3] - .5), side * 2.5 - side * drag * (2.5 + 6.5 * q[:, 4]), .3 + drag * (9 + 6 * q[:, 5]) - 1.15 * np.maximum(0, a - .5)], 1)
        c[:, 2] = np.maximum(c[:, 2], .31 + .01 * q[:, 6])
        w1, w2 = a * (5 + 9 * q[:, 6]) + 6 * q[:, 7], a * (4 + 7 * q[:, 7]) + 6 * q[:, 3]
        lying = c[:, 2] < .33
        e1 = np.stack([np.cos(w1), np.sin(w1), .5 * np.sin(w2) * ~lying], 1) * .020
        e2 = np.stack([-np.sin(w1) * np.cos(w2), np.cos(w1) * np.cos(w2), np.sin(w2) * ~lying], 1) * .012
        self.confetti.place(c, e1, e2, alive)
