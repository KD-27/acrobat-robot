"""Draws the whole robot in FreeCAD, from the sizes in design.py. No window needed:

    freecadcmd cad/robot.py

Writes cad/robot.FCStd (the robot standing), cad/export/*.stl (each moving part, for the simulator) and cad/export/mass.json
(weight, balance point and inertia), and checks that no two parts cut into each other in its three shapes. The shapes themselves are in parts.py.
"""
import json
import os
import sys

import FreeCAD as App
import MeshPart
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from parts import build, overlaps, propeller, shapes, weigh  # noqa: E402

OUT = os.path.join(HERE, "export")


def main():
    parts = build()
    broken = [f"{n} {b.name}" for n, bits in parts.items() for b in bits if not b.shape.isValid() or b.shape.Volume <= 0]
    print("RESULT", "FAIL broken shapes: " + ", ".join(broken) if broken else "PASS every shape is a closed solid")
    mass = {n: dict(zip(("mass", "centre", "inertia"), weigh(bits))) for n, bits in parts.items()}
    total = sum(v["mass"] for v in mass.values())
    for n, v in mass.items():
        if not n.startswith("R_"):
            print(f"  {n:8} {v['mass'] * 1000:6.0f} g   " + ", ".join(f"{b.name} {b.grams:.0f}" for b in sorted(parts[n], key=lambda b: -b.grams)[:9]))
    print(f"RESULT {'PASS' if total < 6.5 else 'FAIL'} weight {total:.2f} kg, limit 6.50 kg")
    bad = overlaps(parts, shapes())
    if "--quick" in sys.argv:
        return
    os.makedirs(OUT, exist_ok=True)
    looks = {}
    for n, bits in parts.items():
        if n.startswith("R_"):
            continue
        for colour in dict.fromkeys(b.colour for b in bits if b.colour != "blade"):
            name = f"{n.replace('L_', '')}_{colour}"
            s = Part.makeCompound([b.shape for b in bits if b.colour == colour])
            mesh = MeshPart.meshFromShape(Shape=s, LinearDeflection=.25, AngularDeflection=.5, Relative=False)
            mesh.write(os.path.join(OUT, name + ".stl"))
            looks.setdefault(n.replace("L_", ""), []).append([name, colour, mesh.CountFacets])
    MeshPart.meshFromShape(Shape=propeller(), LinearDeflection=.2, AngularDeflection=.5, Relative=False).write(os.path.join(OUT, "propeller.stl"))        # on its own, so it can spin
    with open(os.path.join(OUT, "mass.json"), "w") as f:
        json.dump({"total": total, "parts": mass, "looks": looks}, f, indent=1)
    doc = App.newDocument("robot")
    at = shapes()["standing"]
    for n, bits in parts.items():
        g = doc.addObject("App::Part", n)
        g.Placement = at[n]
        for b in bits:
            o = doc.addObject("Part::Feature", b.name)
            o.Shape, o.Label = b.shape, f"{n} {b.name}"
            g.addObject(o)
    doc.recompute()
    doc.saveAs(os.path.join(HERE, "robot.FCStd"))
    print("RESULT", "ALL PASS" if not bad and not broken and total < 6.5 else "SOMETHING FAILED", f"| {sum(q[2] for v in looks.values() for q in v)} triangles")


main()
