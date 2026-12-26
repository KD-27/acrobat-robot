"""Renders the film of the obstacle course.

    blender -b -P media/blender/film.py -- OUT [--size 1280 720] [--samples 32] [--every 1] [--shots 3 4] [--fast]

One picture per file in OUT, so a stopped render carries on where it was. join.py makes the video.
"""
import argparse
import math
import os
import sys
import time

import bpy
import numpy as np
from mathutils import Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import effects  # noqa: E402
import scene as S  # noqa: E402
import care  # noqa: E402
import shots  # noqa: E402

a = argparse.ArgumentParser()
a.add_argument("out")
a.add_argument("--size", type=int, nargs=2, default=(1280, 720))
a.add_argument("--samples", type=int, default=32)
a.add_argument("--every", type=int, default=1)
a.add_argument("--shots", type=int, nargs="*")
a.add_argument("--only", type=int, nargs="*", help="only these pictures")
a.add_argument("--fast", action="store_true", help="rough pictures, to check the cameras")
a.add_argument("--gentle", action="store_true", help="watch heat and memory, rest when needed, and stop after 150 pictures so that Blender starts fresh")
a = a.parse_args(sys.argv[sys.argv.index("--") + 1:])
os.makedirs(a.out, exist_ok=True)

run = dict(np.load(os.path.join(HERE, "run.npz")))
w = S.build(a.size, a.samples)
fx = effects.Effects(w, run)
sc = bpy.context.scene
if a.fast:
    sc.eevee.use_raytracing = sc.eevee.use_fast_gi = sc.render.use_motion_blur = False

T = run["t"]
q = run["quat"].astype(np.float64)
for k in range(1, len(q)):                                      # the same turn can be written two ways: keep to one
    flip = (q[k] * q[k - 1]).sum(-1) < 0
    q[k][flip] *= -1
names = w["d"]["parts"]
arm_at = next(t["pos"] for t in w["d"]["things"] if t["name"] == "arm_0")
w["moving"]["arm"].rotation_mode = "QUATERNION"


def between(data, t):
    i = min(max(int(np.searchsorted(T, t)) - 1, 0), len(T) - 2)
    f = min(max((t - T[i]) / (T[i + 1] - T[i]), 0), 1)
    return data[i] * (1 - f) + data[i + 1] * f


class Moves:
    """The path of one object over three pictures: before, now and after. That is what the motion blur needs."""

    def __init__(self, o, turn):
        self.o, self.turn = o, turn
        for f in (0, 1, 2):
            o.keyframe_insert("location", frame=f)
            if turn:
                o.keyframe_insert("rotation_quaternion", frame=f)
        act = o.animation_data.action
        self.curves = {(c.data_path, c.array_index): c for c in act.layers[0].strips[0].channelbag(act.slots[0]).fcurves}
        for c in self.curves.values():
            for k in c.keyframe_points:
                k.interpolation = "LINEAR"

    def set(self, frame, places, turns=None):
        for path, rows in (("location", places), ("rotation_quaternion", turns)):
            if rows is None or (path != "location" and not self.turn):
                continue
            for i in range(len(rows[0])):
                c = self.curves[path, i]
                c.keyframe_points.foreach_set("co", [v for j in range(3) for v in (frame + j, rows[j][i])])
                c.update()


bones = [Moves(w["bones"][n], True) for n in names]
door, arm, lamps, cam = Moves(w["moving"]["door"], False), Moves(w["moving"]["arm"], True), Moves(w["lamps"], False), Moves(w["cam"], True)
lava = w["M"]["lava"].node_tree.nodes["time"]


def paint(shot, n, f):
    """Sets everything up for picture n of a shot and draws it. f counts through the whole film."""
    times = [shot.time(n + j) for j in (-1, 0, 1)]
    views = [shot.view(n + j) for j in (-1, 0, 1)]
    t, base = times[1], 3 * f
    pos, turn = [between(run["pos"], x) for x in times], [between(q, x) for x in times]
    for j, b in enumerate(bones):
        b.set(base, [p[j] for p in pos], [r[j] for r in turn])
    door.set(base, [between(run["door"], x) for x in times])
    arm.set(base, [(arm_at[0], arm_at[1], 2.7)] * 3, [between(run["arm"], x) for x in times])
    com = [between(run["com"], x) for x in times]
    lamps.set(base, com)
    turns = []
    for v in views:
        r = (Vector(v["aim"]) - Vector(v["eye"])).to_track_quat("-Z", "Y") @ Quaternion((0, 0, 1), math.radians(v.get("roll", 0)))
        if turns and r.dot(turns[-1]) < 0:
            r.negate()
        turns.append(r)
    cam.set(base, [v["eye"] for v in views], turns)
    c, v = w["cam"].data, views[1]
    c.lens, c.dof.use_dof, c.dof.aperture_fstop = v["lens"], not a.fast, v["stop"]
    c.dof.focus_distance = max(.3, float(np.linalg.norm(np.array(v["eye"]) - com[1])))
    thrust, spin = between(run["thrust"], t), between(run["spin"], t)
    for k, (blade, disc, start) in enumerate(w["blades"]):
        fast = min(1.0, float(thrust[k]) / .12)
        blade.rotation_euler.z, blade.hide_render = start + spin[k], fast > .7
        disc.rotation_euler.z = (1 if k in (0, 3) else -1) * f * .43 + k
        disc["fast"], disc.hide_render = min(1.0, .55 + float(thrust[k]) / 40) if fast > .3 else 0.0, fast <= .3
        disc.update_tag()
    for name, things in w["turns"].items():
        s = min(1.0, max(0.0, (float(com[1][0]) - w["d"]["places"][name] - .35) / .5))
        for o in things:
            if o["done"] != s:
                o["done"] = s
                o.update_tag()
    lava.outputs[0].default_value = t * .35
    fx.at(t)
    sc.frame_set(base + 1)
    sc.render.filepath = os.path.join(a.out, f"{f:05d}.png")
    bpy.ops.render.render(write_still=True)


f, begun, drawn = 0, time.time(), 0
for i, shot in enumerate(shots.film(run, w["d"])):
    for n in range(shot.n):
        if (not a.shots or i in a.shots) and (f in a.only if a.only else f % a.every == 0) and not os.path.exists(os.path.join(a.out, f"{f:05d}.png")):
            if a.gentle and not care.ready(f, drawn):
                sys.exit(3)
            paint(shot, n, f)
            drawn += 1
        f += 1
    print(f"SHOT {i} {shot.name}: ends at picture {f}, {(time.time() - begun) / max(1, drawn):.1f} s a picture", flush=True)
