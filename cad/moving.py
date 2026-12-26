"""Checks that no part cuts into another while the robot moves. Uses the real shapes, in poses taken from the full routine:

    python sim/motion.py          first: plays the routine and writes cad/export/motion.json
    freecadcmd cad/moving.py      about two minutes. MOVING=0/3 checks every third pose starting with the first
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from parts import build, overlaps, pose  # noqa: E402

with open(os.path.join(HERE, "export", "motion.json")) as f:
    moments = json.load(f)["poses"]
first, step = map(int, os.environ.get("MOVING", "0/1").split("/"))
moments = moments[first::step]
bad = overlaps(build(), {m["when"]: pose(*m["left"], m["pack"], right=m["right"]) for m in moments}, everything=False)
print(f"RESULT {'FAIL' if bad else 'PASS'} {len(moments)} poses from the routine, {bad} overlaps")
