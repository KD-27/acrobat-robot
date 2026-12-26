"""Plays the full routine once and measures it: how hard and how fast every motor works, compared with its limit.
Also writes cad/export/motion.json: the most different poses it went through, for the check in cad/moving.py.

    python sim/motion.py [seed]
"""
import collections
import json
import math
import os
import sys

import numpy as np

import checks
import build_scene as S
import show

POSES = 48


def main(seed=5):
    t = checks.Try(seed)
    t.start(x=0, y=0, yaw=0)
    r, p, routine = t.r, t.p, show.Show(t.p)
    work, poses = collections.defaultdict(list), []
    where = {n: r.m.joint(n).qposadr[0] for n in S.MOTORS}
    while not routine.done and r.t < 300:
        routine.tick()
        p.tick()
        for n in S.MOTORS:
            work[n.split("_")[-1]].append((float(r.d.actuator_force[r.act[n]]), float(r.d.qvel[r.dof[n]])))
        if r.count % 10 == 0:
            poses.append((f"{r.t:.1f} s, {p.note}", [math.degrees(r.d.qpos[where[n]]) for n in S.MOTORS]))
    print("routine", "done" if routine.done and not routine.failed else f"FAILED {routine.failed}", f"in {r.t:.0f} s")
    print("motor       limit   most  usual   | fastest   | time above 60% of the limit")
    for j, v in work.items():
        a = np.array(v)
        T, w = abs(a[:, 0]), abs(a[:, 1])
        sides = 1 if j == "pack" else 2
        print(f"{j:9} {S.LIMIT[j]:6.1f} {T.max():6.1f} {np.sqrt((T * T).mean()):6.1f} Nm | {w.max():5.0f} rad/s | {(T > .6 * S.LIMIT[j]).sum() * .002 / sides:.1f} s")
    # the poses that differ most from each other (the wheels' own turning does not matter)
    keep = [i for i, n in enumerate(S.MOTORS) if not n.endswith("roll")]
    A = np.array([[q[i] for i in keep] for _, q in poses])
    chosen, far = [0], np.full(len(A), np.inf)
    while len(chosen) < POSES:
        far = np.minimum(far, np.abs(A - A[chosen[-1]]).max(1))
        chosen.append(int(far.argmax()))
    at = {n: i for i, n in enumerate(S.MOTORS)}
    side = lambda q, n: [q[at[f"{n}_{j}"]] for j in ("hip", "knee", "shoulder", "elbow")] + [(q[at[n + "_front"]] + q[at[n + "_rear"]]) / 2]
    out = [dict(when=poses[i][0], left=side(poses[i][1], "L"), right=side(poses[i][1], "R"), pack=poses[i][1][at["pack"]]) for i in sorted(chosen)]
    with open(os.path.join(S.CAD, "motion.json"), "w") as f:
        json.dump({"poses": out}, f, indent=0)
    print(f"{POSES} poses that differ most, by {far.max():.0f} degrees or more, written for the FreeCAD check")


if __name__ == "__main__":
    main(*map(int, sys.argv[1:2]))
