"""Writes the robot as a MuJoCo scene. Every size comes from design.py."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import design as D  # noqa: E402

CAD = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "cad", "export")
with open(os.path.join(CAD, "mass.json")) as f:
    MODEL = json.load(f)                    # shapes, weights and balance points from the FreeCAD model
D.TOTAL = MODEL["total"]
MASS = {n[2:]: p["mass"] for n, p in MODEL["parts"].items() if n.startswith("L_")}


def real(name):
    """The FreeCAD shape and weight of one moving part. The right side is the left one mirrored."""
    kind, side = name.split("_")[-1], "r" if name.startswith("R_") else "l"
    p = MODEL["parts"][name]
    I = p["inertia"]
    out = f'<inertial pos="{" ".join(f"{v:.6f}" for v in p["centre"])}" mass="{p["mass"]:.5f}" fullinertia="{I[0][0]:.4e} {I[1][1]:.4e} {I[2][2]:.4e} {I[0][1]:.4e} {I[0][2]:.4e} {I[1][2]:.4e}"/>'
    return out + "".join(f'<geom {LOOK} type="mesh" mesh="{m}_{side}" material="{colour}"/>' for m, colour, _ in MODEL["looks"][kind])


def meshes():
    names = [m[0] for v in MODEL["looks"].values() for m in v]
    return "".join(f'<mesh name="{m}_{s}" file="{m}.stl" scale=".001 {k} .001" inertia="shell"/>' for m in names for s, k in (("l", ".001"), ("r", "-.001"))) + '<mesh name="propeller" file="propeller.stl" scale=".001 .001 .001" inertia="shell"/>'


LOOK = 'class="look"'


def leg(n, s):
    L, r, w = D.LINK, D.WHEEL_R, D.WHEEL_W
    y = D.BODY[1] / 2 + .022
    out = D.TRACK / 2 - y - .014
    return f"""
      <body name="{n}_thigh" pos="0 {s * y:.4f} 0">{real(n + "_thigh")}
        <joint name="{n}_hip" axis="0 1 0" range="-200 75" damping=".05" armature=".01"/>
        <geom type="capsule" size=".02" fromto="0 0 -.02 0 0 {-L + .02}" class="hit"/>
        <geom type="cylinder" size=".038 .018" euler="90 0 0" class="own"/><geom type="box" size=".027 .009 {L / 2}" pos="0 {-s * .004} {-L / 2}" class="own"/>
        <geom type="cylinder" size=".025 .009" pos="0 {-s * .004} {-L}" euler="90 0 0" class="own"/>
        <body name="{n}_shin" pos="0 {s * .014:.3f} {-L}">{real(n + "_shin")}
          <joint name="{n}_knee" axis="0 1 0" range="7 160" damping=".05" armature=".01"/>
          <geom type="capsule" size=".013" fromto="0 0 -.02 0 0 {-L + .02}" class="hit"/><geom type="box" size=".018 .006 {L / 2}" pos="0 0 {-L / 2}" class="own"/>
          <body name="{n}_wheel" pos="0 {s * out:.4f} {-L}">{real(n + "_wheel")}
            <joint name="{n}_roll" axis="0 1 0" damping=".002" armature=".001"/>
            <geom name="{n}_tyre" type="ellipsoid" size="{r} {w * .75:.4f} {r}" class="tyre"/>
          </body>
        </body>
      </body>"""


def finger(n, k, s):
    """Half of the claw: a hook that closes round a bar lying sideways. The two halves overlap, side by side."""
    R, q = D.FINGER, []
    for i in range(7):                              # from the palm round past the far side
        a = math.radians(12 + 33 * i)
        q.append((s * R * math.sin(a), -R + R * math.cos(a)))
    pairs = list(zip(q, q[1:]))
    line = lambda a, b: f'fromto="{a[0]:.4f} 0 {a[1]:.4f} {b[0]:.4f} 0 {b[1]:.4f}"'
    bits = "".join(f'<geom type="capsule" size=".006" {line(*p)} class="claw"/>' for p in pairs)
    return f"""<body name="{n}_{k}" pos="0 {s * .008} -.014"><joint name="{n}_{k}" axis="0 {-s} 0" range="0 75" damping=".02" armature=".001"/>{real(n + "_" + k)}{bits}</body>"""


def arm(n, s):
    x, y, z = D.SHOULDER
    return f"""
      <body name="{n}_upper" pos="{x} {s * y} {z}">{real(n + "_upper")}
        <joint name="{n}_shoulder" axis="0 -1 0" range="-90 200" damping=".05" armature=".008"/>
        <geom type="capsule" size=".016" fromto="0 0 -.02 0 0 {-D.UPPER + .02}" class="hit" contype="10" conaffinity="1"/><geom type="cylinder" size=".027 .014" pos="0 0 {-D.UPPER}" euler="90 0 0" class="own" contype="8" conaffinity="0"/>
        <body name="{n}_fore" pos="0 {-s * D.INWARD} {-D.UPPER}">{real(n + "_fore")}
          <joint name="{n}_elbow" axis="0 -1 0" range="0 160" damping=".05" armature=".008"/>
          <geom type="capsule" size=".012" fromto="0 0 -.02 0 0 {-D.FORE + .03}" class="hit" contype="10" conaffinity="1"/>
          <body name="{n}_claw" pos="0 0 {-D.FORE + .02}">{real(n + "_claw")}
            <geom type="box" size=".014 .014 .012" class="hit" contype="10" conaffinity="1"/>
            <site name="{n}_grip" pos="0 0 {-.014 - D.FINGER}"/>
            {finger(n, "front", 1)}{finger(n, "rear", -1)}
          </body>
        </body>
      </body>"""


ROTORS = (("UL", 1, 1), ("UR", -1, 1), ("DL", 1, -1), ("DR", -1, -1))       # name, side (left +), upper or lower
SPIN = (1, -1, -1, 1)


def pack():
    """Drawn closed: its own x points up the back, and its z backwards, which is where the propellers push it."""
    (sy, sz), out, c = D.ROTOR, [], -D.PACK_DOWN
    for (n, a, b), w in zip(ROTORS, SPIN):
        px, py = c + b * sz, a * sy
        out.append(f"""
          <geom type="cylinder" size=".022 .016" pos="{px:.4f} {py} .004" class="hit"/>
          <geom type="cylinder" size="{D.PROP_R + .009} .008" pos="{px:.4f} {py} .02" class="hit"/>
          <geom name="{n}_blade" {LOOK} type="mesh" mesh="propeller" pos="{px:.4f} {py} .0226" euler="0 0 {35 * a * b}" material="white"/>
          <geom {LOOK} type="cylinder" size="{D.PROP_R - .002} .0008" pos="{px:.4f} {py} .024" material="blur"/>
          <site name="{n}" pos="{px:.4f} {py} .02"/>""")
    return f"""
      <body name="pack" pos="{D.HINGE[0]} 0 {D.HINGE[1]}" xyaxes="0 0 1 0 1 0">
        {real("pack")}<joint name="pack" axis="0 1 0" range="-1 {D.PACK_MAX}" damping=".3" armature=".04"/>
        <geom type="box" size=".075 .045 .014" pos="{c} 0 0" class="hit"/>
        <site name="lift" pos="{c} 0 0"/>{"".join(out)}
      </body>"""


def robot():
    d, w, h = (v / 2 for v in D.BODY)
    z = D.BODY_UP
    return f"""
    <body name="body" pos="0 0 {D.LEG + D.WHEEL_R}">
      <freejoint name="free"/>{real("body")}
      <geom name="shell" type="box" size="{d} {w} {h}" pos="0 0 {z}" class="hit"/>
      {leg("L", 1)}{leg("R", -1)}{arm("L", 1)}{arm("R", -1)}{pack()}
    </body>"""


MOTORS = [f"{n}_{j}" for n in "LR" for j in ("hip", "knee", "roll", "shoulder", "elbow", "front", "rear")] + ["pack"]
LIMIT = dict(hip=D.HIP, knee=D.KNEE, roll=D.WHEEL, shoulder=D.SHOULDER_T, elbow=D.ELBOW_T, front=D.FINGER_T, rear=D.FINGER_T, pack=D.PACK_TORQUE)


def motors():
    out = [f'<motor name="{n}" joint="{n}" ctrllimited="true" ctrlrange="{-LIMIT[n.split("_")[-1]]} {LIMIT[n.split("_")[-1]]}"/>' for n in MOTORS]
    out += [f'<motor name="{r[0]}" site="{r[0]}" gear="0 0 1 0 0 {-w * D.TORQUE_PER_THRUST}" ctrllimited="true" ctrlrange="0 {D.THRUST_MAX * 1.2}"/>' for r, w in zip(ROTORS, SPIN)]
    return "".join(out)


PAD = 0.6
BLOCKS = dict(near=(5.0, 8.0), far=(11.0, 14.5), h=0.45, half=1.3)       # two platforms with a 3 m gap between them
LADDER = dict(x=3.0, y=-4.0, low=0.5, step=0.18, n=16, half=0.112, face=-0.02)      # rungs between two flat side rails. The rails stand out in front, for the wheels


FLOORS = [(*BLOCKS[k], -BLOCKS["half"], BLOCKS["half"], BLOCKS["h"]) for k in ("near", "far")]         # everything it can stand on: x from, x to, y from, y to, height


def rung(i):
    return LADDER["low"] + LADDER["step"] * i


def playground():
    B = BLOCKS
    out = [f'<geom {LOOK} type="cylinder" size="{PAD} .002" pos="0 0 .001" material="ramp"/><geom {LOOK} type="cylinder" size="{PAD - .07} .002" pos="0 0 .0015" material="hub"/>']
    for a, b in (B["near"], B["far"]):
        out.append(f'<geom type="box" size="{(b - a) / 2} {B["half"]} {B["h"] / 2}" pos="{(a + b) / 2} 0 {B["h"] / 2}" material="step" class="ground"/>')
        out += [f'<geom {LOOK} type="box" size=".05 {B["half"]} .002" pos="{x} 0 {B["h"] + .001}" material="ramp"/>' for x in (a + .05, b - .05)]
    return "".join(out) + ladder()


def ladder():
    L = LADDER
    top = rung(L["n"] - 1) + .15
    out = [f'<geom name="rung{i}" type="capsule" size="{D.RUNG_R}" fromto="{L["x"]} {L["y"] - L["half"]} {rung(i):.3f} {L["x"]} {L["y"] + L["half"]} {rung(i):.3f}" material="white" class="rung"/>' for i in range(L["n"])]
    out += [f'<geom type="box" size=".025 .054 {top / 2}" pos="{L["x"] + L["face"] + .025} {L["y"] + s * (L["half"] + .054)} {top / 2}" material="step" class="ground" conaffinity="6"/>' for s in (-1, 1)]
    return "".join(out)


scenery = playground            # what stands around the robot. The obstacle course puts its own here


def xml():
    extra = scenery()
    return f"""<mujoco model="acrobat robot">
  <option timestep=".001" integrator="implicitfast" cone="elliptic" impratio="10"/><statistic extent="8"/>
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="4096"/><map znear=".005" zfar="60"/>
    <headlight ambient=".32 .32 .36" diffuse=".25 .25 .25" specular="0 0 0"/><rgba haze=".72 .80 .90 1"/></visual>
  <default>
    <default class="look"><geom contype="0" conaffinity="0" mass="0" group="1"/></default>
    <default class="hit"><geom contype="2" conaffinity="9" friction=".5" group="3" rgba="0 0 0 0"/></default>
    <default class="own"><geom contype="0" conaffinity="8" mass="0" friction=".3" solref=".006 1" group="3" rgba="0 0 0 0"/></default>
    <default class="claw"><geom contype="12" conaffinity="0" friction=".8 .01 .001" group="3" rgba="0 0 0 0" solref=".006 1"/></default>
    <default class="tyre"><geom contype="2" conaffinity="9" friction="1.1 .005 .0001" solref=".008 1" group="3" rgba="0 0 0 0"/></default>
    <default class="rung"><geom contype="1" conaffinity="6" friction=".8 .01 .001"/></default>
    <default class="ground"><geom contype="1" conaffinity="2" friction="1.1 .005 .0001"/></default>
  </default>
  <compiler meshdir="{CAD}"/>
  <asset>{meshes()}
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".45 .62 .82" rgb2=".86 .91 .96" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1=".30 .33 .37" rgb2=".34 .37 .41" mark="edge" markrgb=".42 .46 .5" width="512" height="512"/>
    <material name="floor" texture="grid" texrepeat="2 2" texuniform="true" reflectance=".08"/>
    <material name="white" rgba=".92 .93 .95 1" specular=".6" shininess=".6"/><material name="dark" rgba=".13 .14 .17 1" specular=".5"/>
    <material name="orange" rgba="1 .42 .08 1" specular=".5"/><material name="tyre" rgba=".06 .06 .07 1"/><material name="hub" rgba=".25 .27 .31 1"/>
    <material name="ramp" rgba=".98 .74 .12 1"/><material name="blur" rgba=".85 .92 1 .22"/><material name="step" rgba=".20 .48 .78 1"/><material name="wall" rgba=".80 .82 .86 1"/><material name="track" rgba=".17 .19 .23 1"/><material name="lava" rgba="1 .22 .05 1" emission=".7"/><material name="done" rgba=".15 .80 .35 1" emission=".25"/><material name="glow" rgba=".2 .95 1 1" emission="1"/>
  </asset>
  <worldbody>
    <light name="sun" pos="-1 -1 4" dir=".25 .25 -1" directional="true" diffuse=".85 .82 .76" castshadow="true"/>
    <geom name="floor" type="plane" size="0 0 1" material="floor" class="ground"/>{extra}{robot()}
  </worldbody>
  <actuator>{motors()}</actuator>
</mujoco>"""
