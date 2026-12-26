"""Every piece of the robot, drawn from the sizes in design.py, and where each moving part goes. Millimetres and grams.
Every moving part is drawn in its own frame, the same one the simulator uses: origin on its joint, x forward, y left, z up."""
import math
import os
import sys

import Part
from FreeCAD import Placement, Rotation
from FreeCAD import Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import design as D  # noqa: E402

OUT = os.path.join(HERE, "export")
MM = 1000.0
X, Y, Z = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)
# grams per cubic millimetre
CARBON, NYLON, ALU, FOAM_RUBBER, STEEL = 1.6e-3, 1.15e-3, 2.7e-3, .5e-3, 7.8e-3
# Peak torque per kilogram, from real geared motors with about the same torque. cad/README.md has the sources
KNEE, MEDIUM, SMALL, WHEEL = 44.7, 38.5, 28.8, 12.0


# ---- simple shapes
def box(x0, x1, y0, y1, z0, z1, r=0.0, along=None):
    b = Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))
    if r:
        e = [k for k in b.Edges if along is None or abs(k.tangentAt(k.FirstParameter).dot(along)) > .9]
        b = b.makeFillet(r, e)
    return b


def rod(a, b, r):
    a, b = V(*a), V(*b)
    return Part.makeCylinder(r, (b - a).Length, a, b - a)


def disc(x, z, r, y0, y1, edge=0.0):
    """A cylinder lying sideways."""
    c = Part.makeCylinder(r, y1 - y0, V(x, y0, z), Y)
    return c.makeChamfer(edge, [e for e in c.Edges if e.Closed]) if edge else c


def link(z1, r0, r1, y0, y1, edge=1.5):
    """A flat arm between two round ends: from the origin to z1, with these radii."""
    L = abs(z1)
    s = (r0 - r1) / L
    c = math.sqrt(1 - s * s)
    p = [V(r0 * c, y0, -r0 * s), V(r1 * c, y0, -L - r1 * s), V(0, y0, -L - r1), V(-r1 * c, y0, -L - r1 * s), V(-r0 * c, y0, -r0 * s), V(0, y0, r0)]
    w = Part.Wire([Part.makeLine(p[0], p[1]), Part.Arc(p[1], p[2], p[3]).toShape(), Part.makeLine(p[3], p[4]), Part.Arc(p[4], p[5], p[0]).toShape()])
    f = Part.Face(w).extrude(V(0, y1 - y0, 0))
    return f.makeChamfer(edge, [e for e in f.Edges if abs(e.tangentAt(e.FirstParameter).y) < .1]) if edge else f


def hollow(s, inner):
    return s.cut(inner)


def mirror(s):
    return s.mirror(V(0, 0, 0), Y)


class Bit:
    """One piece: its shape, colour and weight. `stuff` is a density, `grams` a known weight."""

    def __init__(self, name, shape, colour, stuff=None, grams=None):
        self.name, self.shape, self.colour = name, shape, colour
        self.grams = shape.Volume * stuff if grams is None else grams


def motor(name, torque, x, z, r, y0, y1, colour="dark", per_kg=MEDIUM, edge=1.5):
    grams = 1000 * torque / per_kg
    b = Bit(name, disc(x, z, r, y0, y1, edge), colour, grams=grams)
    density = grams / b.shape.Volume * 1000
    assert density < 3.2, f"{name} would be too dense: {density:.1f} g/cm3"        # small geared motors reach about 3.1
    return b


# ---- the moving parts, left side. The right side is the mirror image
def body():
    w = D.BODY[1] * MM / 2
    sx, sy, sz = (v * MM for v in D.SHOULDER)
    out = []
    # two carbon side plates carry everything: motors, legs, arms and the drone's hinge
    plate = box(-33, 33, w - 5, w - 3, -30, 306, 14, Y)
    for z, r in ((59, 20), (109, 23), (165, 25), (218, 20)):
        plate = plate.cut(disc(0, z, r, w - 10, w))
    plate = plate.cut(disc(0, 0, 12, w - 10, w)).cut(disc(sx, sz, 12, w - 10, w))
    out += [Bit("side plate left", plate, "dark", CARBON), Bit("side plate right", mirror(plate), "dark", CARBON)]
    hip, arm = motor("hip motor left", D.HIP, 0, 0, 35, w - 43, w - 5), motor("shoulder motor left", D.SHOULDER_T, sx, sz, 33, w - 43, w - 5, edge=4)
    for m in (hip, arm):
        out += [m, Bit(m.name.replace("left", "right"), mirror(m.shape), m.colour, grams=m.grams)]
    # shafts through the plates to the limbs
    for name, x, z, out_ in (("hip shaft", 0, 0, w + 2.5), ("shoulder shaft", sx, sz, sy - 11.5)):
        s = disc(x, z, 10, w - 5, out_).cut(disc(x, z, 7, w - 6, out_ + 1))
        out += [Bit(name + " left", s, "hub", ALU), Bit(name + " right", mirror(s), "hub", ALU)]
    out.append(Bit("battery", box(-24, 24, -34, 34, 42, 184, 4), "hub", grams=D.BATTERY * MM))
    out.append(Bit("computer and power", box(-30, 30, -36, 36, 187, 204, 2), "hub", grams=150))
    out.append(Bit("wires and screws", box(6, 45, -40, 40, 206, 240), "dark", grams=150))
    out.append(motor("hinge motor", D.PACK_TORQUE / 4, -18, 228, 22, -30, 30, per_kg=SMALL))       # a second gear stage at the hinge gives four times as much
    # covers
    top = box(-50, 50, -w, w, 156, 321, 14, Z)
    top = top.makeFillet(8, [e for e in top.Edges if abs(e.BoundBox.ZMin - 321) < .01 and e.BoundBox.ZLength < .01])
    top = hollow(top, box(-48.9, 48.9, -w + 1.1, w - 1.1, 150, 319.9, 12.9, Z))
    low = hollow(box(-41, 41, -w, w, -39, 155, 12, Z), box(-40, 40, -w + 1, w - 1, -38, 160, 11, Z))
    holes = [disc(0, 0, 12, -w - 5, w + 5), disc(sx, sz, 12, -w - 5, w + 5)] + [box(-60, -40, y - 5, y + 5, 288, 322) for y in (-28, 28)]
    chest, eyes = box(47.4, 53, -38, 38, 205, 285, 2.4), [box(51, 54, y - 11, y + 11, 246, 259, 1.4) for y in (-19, 19)]
    top = top.cut(chest)
    for h in holes:
        top, low = top.cut(h), low.cut(h)
    chest = hollow(chest, box(46, 51.5, -36.5, 36.5, 206.5, 283.5))
    for e in eyes:
        chest = chest.cut(e)
    out += [Bit("top cover", top, "white", NYLON), Bit("lower cover", low, "dark", NYLON), Bit("chest panel", chest, "orange", NYLON)]
    out += [Bit("eye " + n, e, "glow", NYLON) for n, e in zip(("right", "left"), eyes)]
    # brackets out to the hinge
    hx, hz = (v * MM for v in D.HINGE)
    for y, n in ((28, "left"), (-28, "right")):
        b = box(hx, -39, y - 4, y + 4, hz - 13, hz + 9).fuse(disc(hx, hz, 13, y - 4, y + 4)).cut(disc(hx, hz, 8.2, y - 5, y + 5))
        out.append(Bit("hinge bracket " + n, b, "hub", ALU))
    return out


def thigh():
    L = D.LINK * MM
    out = [motor("knee motor", D.KNEE, 0, 0, 38, -18, 19, per_kg=KNEE)]
    a = link(-L, 36, 25, -13, 5)
    inner = link(-L, 33.5, 22.5, -10.5, 2.5, 0)
    a = a.cut(inner).cut(disc(0, 0, 38, -18, 19)).cut(disc(0, -L, 9, -20, 20))
    for z, r in ((-72, 13), (-108, 11), (-138, 8)):                     # lighter, and it looks like a machine
        a = a.cut(disc(0, z, r, -20, 20))
    out += [Bit("thigh", a, "white", NYLON), Bit("knee pin", disc(0, -L, 9, -13, 24).cut(disc(0, -L, 6, -20, 30)), "hub", ALU)]
    out.append(Bit("knee belt", link(-L, 20, 16, -3.6, .4, 0).cut(link(-L, 18.4, 14.4, -5, 2, 0)).cut(disc(0, 0, 38, -18, 19)), "dark", NYLON))
    return out


def shin():
    L, out_y = D.LINK * MM, D.TRACK * MM / 2 - (D.BODY[1] * MM / 2 + 22) - 14
    a = link(-L, 21, 17, -6, 6)
    a = a.cut(link(-L, 18.5, 14.5, -3.5, 3.5, 0)).cut(disc(0, -L, 8, -20, 20)).cut(disc(0, 0, 9.2, -20, 20))
    for z in (-50, -90, -130):
        a = a.cut(disc(0, z, 9, -20, 20))
    cap = disc(0, 0, 21, 6, 9.5, 1.2).cut(disc(0, 0, 9.2, -20, 20))
    axle = disc(0, -L, 8, -6, out_y - 16)
    m = motor("wheel motor", D.WHEEL, 0, -L, 26.5, out_y - 16, out_y + 8, per_kg=WHEEL)     # its fixed half and its gears hang on the shin
    return [Bit("shin", a, "dark", NYLON), Bit("knee cap", cap, "orange", NYLON), Bit("axle", axle, "hub", ALU), m]


def wheel():
    r, w = D.WHEEL_R * MM, D.WHEEL_W * MM / 2
    tyre = disc(0, 0, r, -w, w)
    tyre = tyre.makeFillet(7, [e for e in tyre.Edges if e.Closed]).cut(disc(0, 0, r - 11, -w - 1, w + 1))
    rim = disc(0, 0, r - 11, -w + 1, w - 1).cut(disc(0, 0, r - 14, -w, w))
    hub = disc(0, 0, 17, 9.5, w - 1, 1).fuse(rim)
    for i in range(5):
        s = box(-5, 5, 9.5, w - 2, 12, r - 12)
        s.rotate(V(0, 0, 0), Y, 72 * i)
        hub = hub.fuse(s)
    return [Bit("tyre", tyre, "tyre", FOAM_RUBBER), Bit("rim", hub.removeSplitter(), "orange", NYLON)]


def upper():
    L = D.UPPER * MM
    a = link(-L, 21, 19, -11, 11)
    a = a.cut(link(-L, 18.8, 16.8, -8.8, 8.8, 0)).cut(disc(0, -L, 27.6, -16, 15)).cut(disc(0, 0, 10.2, -20, 9))
    for z in (-42, -78):
        a = a.cut(disc(0, z, 12.5, -20, 20))
    m = motor("elbow motor", D.ELBOW_T, 0, -L, 27, -14, 14, per_kg=SMALL)
    return [Bit("upper arm", a, "white", NYLON), m, Bit("shoulder cap", disc(0, 0, 17, 11, 15, 1.2), "orange", NYLON),
            Bit("elbow shaft", disc(0, -L, 8, -18.5, -14), "hub", ALU)]


def fore():
    L = (D.FORE - .02) * MM
    a = link(-L + 14, 20, 17, -11.5, 11.5)
    pocket = box(-14.6, 14.6, -10, 10, -L - 5, -17)
    servos = [Bit(f"finger servo {i + 1}", box(-12.5, 12.5, -9.8, 9.8, z - 38, z, 1.5), "hub", grams=D.FINGER_SERVO * MM) for i, z in enumerate((-22, -62))]
    a = a.cut(pocket).cut(disc(0, 0, 8.3, 5, 20)).cut(box(-30, 30, -20, 20, -L - 20, -L + 14.5))
    band = disc(0, 0, 14, -14.5, -11.5, 1)
    return [Bit("forearm", a, "dark", NYLON), Bit("elbow cap", band, "orange", NYLON)] + servos


def claw():
    a = box(-10, 10, -17.6, 17.6, -7, 14, 3, Z)
    a = a.cut(box(-16, 16, -14.5, 14.5, -9, 8))
    ears = [box(-7, 7, y - 1.7, y + 1.7, -20, 10) for y in (-15.9, 0, 15.9)]
    for e in ears:
        a = a.fuse(e)
    pin = rod((0, -17.6, -14), (0, 17.6, -14), 2.5)
    a = a.cut(pin)
    return [Bit("palm", a, "dark", NYLON), Bit("finger pin", pin, "hub", STEEL)]


def finger(side):
    """A hook that closes round a bar lying sideways."""
    R, p = D.FINGER * MM, []
    for i in range(7):
        a = math.radians(12 + 33 * i)
        p.append(V(side * R * math.sin(a), 0, -R + R * math.cos(a)))
    out = Part.makeSphere(6, p[0])
    for a, b in zip(p, p[1:]):
        out = out.fuse(Part.makeCylinder(6, (b - a).Length, a, b - a)).fuse(Part.makeSphere(6, b))
    root = rod((0, -6, 0), (0, 6, 0), 6.5)
    link_ = Part.makeCylinder(5, p[0].Length, V(0, 0, 0), p[0])
    out = out.fuse(root).fuse(link_).cut(rod((0, -9, 0), (0, 9, 0), 2.6))
    return [Bit("finger", out, "orange", NYLON)]


def propeller():
    """Two blades that get narrower and flatter towards the tips."""
    r, out = D.PROP_R * MM - 3, Part.makeCylinder(11, 6, V(0, 0, -2.2))
    for side in (0, 180):
        wires = []
        for x, wide, twist, thick in ((9, 14, 26, 3.4), (r * .3, 25, 19, 2.6), (r * .65, 21, 12, 1.9), (r - 4, 11, 8, 1.2)):
            w = Part.makePolygon([V(x, -wide / 2, 0), V(x, 0, thick / 2), V(x, wide / 2, 0), V(x, 0, -thick / 2), V(x, -wide / 2, 0)])
            w.rotate(V(x, 0, 0), X, twist)
            wires.append(w)
        b = Part.makeLoft(wires, True)
        b.rotate(V(0, 0, 0), Z, side)
        out = out.fuse(b)
    return out


def pack():
    """Its own frame: x up the back, y left, z backwards, which is where the propellers push."""
    c, (sy, sx), r = -D.PACK_DOWN * MM, (v * MM for v in D.ROTOR), D.PROP_R * MM
    tube = rod((0, -60, 0), (0, 60, 0), 8).cut(rod((0, -61, 0), (0, 61, 0), 6))
    out = [Bit("hinge tube", tube, "hub", ALU)]
    for y in (-45, 45):
        a = box(c + 64, 0, y - 7, y + 7, -7, 7, 3, X).fuse(rod((0, y - 7, 0), (0, y + 7, 0), 14)).cut(rod((0, y - 8, 0), (0, y + 8, 0), 8.1))
        out.append(Bit("rail " + ("left" if y > 0 else "right"), a, "orange", NYLON))
    shell = box(c - 75, c + 60, -52, 52, -14, 14, 9, Z)
    shell = hollow(shell, box(c - 73.6, c + 58.6, -50.6, 50.6, -12.6, 12.6, 7.6, Z))
    out.append(Bit("speed controllers", box(c - 40, c + 40, -30, 30, -8, 4, 2), "hub", grams=88))
    out.append(Bit("badge", box(c - 40, c + 40, -24, 24, 14, 17, 1.2), "orange", NYLON))
    arms, k = [], 0
    for b in (1, -1):
        for a in (1, -1):
            k += 1
            p = V(c + b * sx, a * sy, 0)
            q = V(c + b * 42, a * 34, 0)
            arm = Part.makeCylinder(9, (p - q).Length, q, p - q)
            shell = shell.cut(arm)
            bore = Part.makeCylinder(7.8, (p - q).Length + 2, q - (p - q).normalize(), p - q)
            seat = Part.makeCylinder(22, 12, p + V(0, 0, -12))
            arms.append(Bit(f"arm {k}", arm.cut(bore).cut(Part.makeCylinder(22, 34, p + V(0, 0, -12))), "dark", CARBON))
            mount = seat.cut(Part.makeCylinder(20, 9, p + V(0, 0, -10.5)))
            out.append(Bit(f"motor mount {k}", mount, "dark", NYLON))
            out.append(Bit(f"lift motor {k}", Part.makeCylinder(22, 19, p), "hub", grams=D.LIFT_MOTOR * MM))
            out.append(Bit(f"cap {k}", Part.makeCone(10, 5, 9, p + V(0, 0, 26.5)), "orange", NYLON))
            blade = propeller()
            blade.rotate(V(0, 0, 0), Z, 35 * a * b)
            blade.translate(p + V(0, 0, 22.6))
            out.append(Bit(f"propeller {k}", blade, "blade", grams=28))
            ring = Part.makeTorus(r + 7, 3.2, p + V(0, 0, 20)).cut(Part.makeTorus(r + 7, 2.4, p + V(0, 0, 20)))
            out.append(Bit(f"guard {k}", ring, "orange", CARBON))
            for j in range(3):                                          # three thin rods hold the guard, just under the propeller
                t = math.atan2(a * sy, b * sx) + math.radians((-70, 0, 70)[j])
                e = V(math.cos(t), math.sin(t), 0)
                s = Part.makeCylinder(2, r + 7 - 3.0 - 21, p + e * 21 + V(0, 0, -4), e + V(0, 0, 24 / (r - 20)) * .9)
                s = s.cut(Part.makeTorus(r + 7, 3.2, p + V(0, 0, 20))).cut(Part.makeCylinder(22, 40, p + V(0, 0, -12)))
                out.append(Bit(f"guard rod {k}{j + 1}", s, "dark", CARBON))
    return out + arms + [Bit("pack cover", shell, "white", NYLON)]


# ---- putting it together
LEFT = dict(thigh=thigh, shin=shin, wheel=wheel, upper=upper, fore=fore, claw=claw, front=lambda: finger(1), rear=lambda: finger(-1))
R_ = lambda axis, deg, at: Placement(V(*at), Rotation(axis, deg))


def pose(hip, knee, shoulder, elbow, claw, pack, right=None):
    """Where every moving part is, as the simulator has it. Degrees, for both sides,
    or for the left side only when `right` gives the other one: (hip, knee, shoulder, elbow, claw). Heights are above the hips."""
    b2, L = D.BODY[1] * MM / 2, D.LINK * MM
    at = {"body": Placement(), "pack": Placement(V(D.HINGE[0] * MM, 0, D.HINGE[1] * MM), Rotation(V(0, 0, 1), V(0, 1, 0), V(-1, 0, 0), "XYZ")) * R_(Y, pack, (0, 0, 0))}
    for n, s in (("L", 1), ("R", -1)):
        if n == "R" and right:
            hip, knee, shoulder, elbow, claw = right
        t = R_(Y, hip, (0, s * (b2 + 22), 0))
        k = t * R_(Y, knee, (0, s * 14, -L))
        w = k * Placement(V(0, s * (D.TRACK * MM / 2 - b2 - 36), -L), Rotation())
        u = R_(Y, -shoulder, (D.SHOULDER[0] * MM, s * D.SHOULDER[1] * MM, D.SHOULDER[2] * MM))
        f = u * R_(Y, -elbow, (0, -s * D.INWARD * MM, -D.UPPER * MM))
        c = f * R_(Y, 0, (0, 0, -(D.FORE - .02) * MM))
        at.update({f"{n}_thigh": t, f"{n}_shin": k, f"{n}_wheel": w, f"{n}_upper": u, f"{n}_fore": f, f"{n}_claw": c,
                   f"{n}_front": c * R_(Y, -claw, (0, s * 8, -14)), f"{n}_rear": c * R_(Y, claw, (0, -s * 8, -14))})
    return at


def shapes():
    k = math.degrees(2 * math.acos(D.LEG / (2 * D.LINK)))
    b = D.BOX
    return {"standing": pose(-k / 2, k, D.REST["shoulder"], D.REST["elbow"], 0, 0),
            "box": pose(b["hip"], b["knee"], b["shoulder"], b["elbow"], b["claw"], b["pack"]),
            "climbing": pose(-52, 47, 150, 40, 0, 0),
            "drone open": pose(-k / 2, k, D.REST["shoulder"], D.REST["elbow"], 0, D.PACK_MAX)}


def weigh(bits):
    """Weight (kg), balance point (m) and inertia about it (kg m2)."""
    solids = [(k, b.grams * k.Volume / b.shape.Volume) for b in bits for k in b.shape.Solids]
    m = sum(g for _, g in solids)
    c = sum((k.CenterOfMass * g for k, g in solids), V(0, 0, 0)) * (1 / m)
    I = [[0.0] * 3 for _ in range(3)]
    for k, g in solids:
        M, q, d = k.MatrixOfInertia, g / k.Volume, k.CenterOfMass - c
        J = [[M.A11, M.A12, M.A13], [M.A21, M.A22, M.A23], [M.A31, M.A32, M.A33]]
        for i in range(3):
            for j in range(3):
                I[i][j] += J[i][j] * q + g * ((d.Length ** 2 if i == j else 0) - d[i] * d[j])
    return m / 1e3, [v / 1e3 for v in c], [[v * 1e-9 for v in row] for row in I]


def build():
    parts = {"body": body(), "pack": pack()}
    for n, make in LEFT.items():
        bits = make()
        parts["L_" + n] = bits
        parts["R_" + n] = [Bit(b.name, mirror(b.shape), b.colour, grams=b.grams) for b in bits]
    return parts


def overlaps(parts, shapes, everything=True):
    """Every pair of pieces that share space, in every shape. Pieces of one moving part are only compared once, or not at all."""
    bad = 0
    for i, (shape, at) in enumerate(shapes.items()):
        placed = []
        for n, bits in parts.items():
            for b in bits:
                s = b.shape.copy()
                s.Placement = at[n].multiply(s.Placement)
                placed.append((n, b.name, s, s.BoundBox))
        worst = []
        for a in range(len(placed)):
            for b in range(a + 1, len(placed)):
                p, q = placed[a], placed[b]
                if p[0] == q[0] and (i or not everything) or not p[3].intersect(q[3]):
                    continue
                v = p[2].common(q[2]).Volume
                if v > 1.0:
                    worst.append((v, f"{p[0]} {p[1]} / {q[0]} {q[1]}"))
        bad += len(worst)
        if everything or worst:
            print(f"RESULT {'FAIL' if worst else 'PASS'} {shape}: {len(worst)} overlaps between {len(placed)} pieces")
        for v, w in sorted(worst, reverse=True)[:14]:
            print(f"         {v:8.0f} mm3  {w}")
    return bad
