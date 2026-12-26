"""Runs the obstacle course in the simulator and writes down where every part is, for Blender.

    python media/blender/record.py        media/blender/run.npz and course.json
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "sim"))
import body  # noqa: E402

import mujoco  # noqa: E402

import build_scene as S  # noqa: E402
import course as C  # noqa: E402
import pilot  # noqa: E402

EVERY = 2                                       # one moment kept every 2 control steps: 250 a second, enough for slow motion


def main():
    C.use()
    r = body.Robot()
    p = pilot.Pilot(r)
    c = C.Course(p)
    m, d = r.m, r.d
    parts = [i for i in range(m.nbody) if m.body_rootid[i] == r.body]
    keep = {k: [] for k in ("t", "pos", "quat", "com", "vel", "thrust", "spin", "door", "arm", "step", "speed", "weight", "wheel")}
    notes, angle, n = [], np.zeros(4), 0
    while not c.done:
        c.tick()
        p.tick()
        angle += np.array(S.SPIN) * np.sqrt(np.maximum(0, r.thrust)) * 230 * pilot.TICK          # rad, about the real speed of such propellers
        if n % EVERY == 0:
            row = dict(t=r.t, pos=d.xpos[parts], quat=d.xquat[parts], com=r.p, vel=r.vel, thrust=r.thrust, spin=angle, door=d.mocap_pos[c.door], arm=d.mocap_quat[c.arm],
                       step=c.at, speed=r.speed, weight=r.weight, wheel=[d.xpos[m.body(f"{s}_wheel").id] for s in "LR"])
            for k, v in row.items():
                keep[k].append(np.array(v, np.float64))
            if not notes or notes[-1][1:] != [p.note, p.mode]:
                notes.append([r.t, p.note, p.mode])
        n += 1
    if c.failed:
        sys.exit(f"It stopped after {r.t:.0f} s: {c.failed}")
    np.savez_compressed(os.path.join(HERE, "run.npz"), **{k: np.array(v, np.float32 if k != "t" else np.float64) for k, v in keep.items()})

    kind = {int(getattr(mujoco.mjtGeom, "mjGEOM_" + k.upper())): k for k in ("box", "capsule", "cylinder")}
    things = []
    for g in range(m.ngeom):
        if g in r.mine or m.geom(g).name == "floor":
            continue
        moving = m.body(m.geom_bodyid[g]).name
        things.append(dict(name=m.geom(g).name, kind=kind[int(m.geom_type[g])], pos=m.geom_pos[g].tolist(), quat=m.geom_quat[g].tolist(), size=m.geom_size[g].tolist(),
                           colour=m.material(m.geom_matid[g]).name if m.geom_matid[g] >= 0 else "", body="" if moving == "world" else moving))
    looks = {m.body(i).name: S.MODEL["looks"].get(m.body(i).name.split("_")[-1], []) for i in parts}
    with open(os.path.join(HERE, "course.json"), "w") as f:
        json.dump(dict(parts=[m.body(i).name for i in parts], looks=looks, blades=[dict(pos=[-S.D.PACK_DOWN + b * S.D.ROTOR[1], a * S.D.ROTOR[0], .0226], turn=35 * a * b, way=w) for (_, a, b), w in zip(S.ROTORS, S.SPIN)],
                       disc=S.D.PROP_R, things=things, notes=notes, names=C.PARTS, places=C.PLACES, end=C.END, lava=[C.ONE[1], C.TWO[0]], jet=C.JET,
                       rings=[[C.CORK + a, b, z, q] for a, b, z, q in C.RINGS]), f, indent=1)
    print(f"{r.t:.1f} s, {len(keep['t'])} moments, {len(things)} things")


main()
