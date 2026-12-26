"""Builds the obstacle course in Blender: the robot and the obstacles from the simulator, a city at sunset around them."""
import json
import math
import os
import random

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.join(HERE, "..", "..", "cad", "export")
HORIZON, SUNSET, NIGHT = (1.0, .27, .06), (.36, .06, .20), (.018, .024, .095)       # colours of the sky, from low to high
SUN = 38.0                              # deg, where the sun goes down: ahead and to the left of the track
WIDE = 5.4                              # m, the deck


# ---- small helpers for materials
class Nodes:
    """Short names for building a material out of nodes."""

    def __init__(self, tree):
        self.t = tree
        tree.nodes.clear()

    def add(self, kind, out=0, **k):
        n = self.t.nodes.new(kind)
        given = {}
        for key, v in k.items():
            if key.startswith("i_"):
                given[key[2:]] = v
            else:
                setattr(n, key, v)
        for key, v in given.items():
            s = n.inputs[int(key) if key.isdigit() else key.replace("_", " ")]
            if hasattr(v, "is_output") or hasattr(v, "links"):
                self.t.links.new(v, s)
            else:
                s.default_value = v if not isinstance(v, tuple) or len(v) != 3 or s.type != "RGBA" else (*v, 1)
        return n.outputs[out] if n.outputs else n

    def math(self, op, a, b=0.0, c=0.0):
        return self.add("ShaderNodeMath", operation=op, i_0=a, i_1=b, i_2=c)

    def ramp(self, x, *stops, mode="LINEAR"):
        n = self.t.nodes.new("ShaderNodeValToRGB")
        e = n.color_ramp.elements
        n.color_ramp.interpolation = mode
        while len(e) < len(stops):
            e.new(.5)
        for q, (at, colour) in zip(e, stops):
            q.position = at
            q.color = (*colour, 1) if isinstance(colour, tuple) else (colour, colour, colour, 1)
        self.t.links.new(x, n.inputs[0])
        return n.outputs[0]

    def mix(self, f, a, b):
        return self.add("ShaderNodeMix", out=2, data_type="RGBA", i_0=f, i_6=a, i_7=b)

    def surface(self, s):
        self.add("ShaderNodeOutputMaterial", i_Surface=s)


def material(name):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    return m, Nodes(m.node_tree)


def plain(name, colour, rough=.4, metal=0.0, coat=0.0, glow=0.0, bump=0.0):
    m, n = material(name)
    k = dict(i_Base_Color=colour, i_Roughness=rough, i_Metallic=metal, i_Coat_Weight=coat, i_Coat_Roughness=.08)
    if glow:
        k.update(i_Emission_Color=colour, i_Emission_Strength=glow)
    if bump:
        noise = n.add("ShaderNodeTexNoise", i_Scale=260.0, i_Detail=2.0)
        k.update(i_Normal=n.add("ShaderNodeBump", i_Strength=bump, i_Distance=.001, i_Height=noise))
    n.surface(n.add("ShaderNodeBsdfPrincipled", **k))
    return m


def fogged(n, shader, near=.0062, low=.011):
    """Far away and low down, everything fades into the evening haze."""
    far = n.add("ShaderNodeCameraData", out=1)
    z = n.add("ShaderNodeSeparateXYZ", out=2, i_Vector=n.add("ShaderNodeNewGeometry"))
    a = n.math("SUBTRACT", 1.0, n.math("EXPONENT", n.math("MULTIPLY", far, -near)))
    b = n.math("MINIMUM", n.math("MULTIPLY", n.math("MAXIMUM", n.math("SUBTRACT", -4.0, z), 0.0), low), .96)
    f = n.math("MAXIMUM", a, b)
    haze = n.mix(n.math("MINIMUM", n.math("MULTIPLY", n.math("ADD", z, 60.0), .008), 1.0), (.055, .035, .12), (.46, .13, .14))
    return n.add("ShaderNodeMixShader", i_0=f, i_1=shader, i_2=n.add("ShaderNodeEmission", i_Color=haze, i_Strength=.55))


def materials():
    M = dict(
        white=plain("white", (.82, .84, .88), .28, coat=.8), dark=plain("dark", (.016, .018, .022), .42, .3, bump=.25), orange=plain("orange", (1.0, .17, .012), .25, coat=1.0),
        hub=plain("hub", (.20, .21, .23), .3, .9), tyre=plain("tyre", (.012, .012, .013), .75, bump=.6), glow=plain("glow", (.02, .75, 1.0), glow=6.0), wall=plain("wall", (.30, .32, .37), .32, .7, bump=.1),
        step=plain("step", (.02, .055, .16), .22, .5, .6), line=plain("line", (.8, .85, 1.0), glow=.55), amber=plain("amber", (1.0, .30, .01), glow=1.5), cyan=plain("cyan", (.004, .33, 1.0), glow=2.4),
        steel=plain("steel", (.75, .77, .8), .2, 1.0), black=plain("black", (.01, .01, .012), .3, coat=.5), chalk=plain("chalk", (.85, .86, .9), .4, glow=.35))
    # neon that turns from orange to green when the obstacle's own value goes from 0 to 1
    m, n = material("neon")
    done = n.add("ShaderNodeAttribute", out=2, attribute_type="OBJECT", attribute_name="done")
    c = n.mix(done, (1.0, .06, .0), (.0, 1.0, .06))
    n.surface(n.add("ShaderNodeBsdfPrincipled", i_Base_Color=c, i_Roughness=.3, i_Emission_Color=c, i_Emission_Strength=1.7))
    M["neon"] = m
    # wet deck: dark, with puddles that mirror the lights
    m, n = material("deck")
    at = n.add("ShaderNodeNewGeometry")
    wet = n.add("ShaderNodeTexNoise", i_Vector=at, i_Scale=.55, i_Detail=5.0, i_Roughness=.6)
    grit = n.add("ShaderNodeTexNoise", i_Vector=at, i_Scale=90.0, i_Detail=2.0)
    rough = n.ramp(wet, (.42, .06), (.62, .42))
    tile = n.add("ShaderNodeTexBrick", out=1, i_Vector=at, i_Scale=1.0, i_Mortar_Size=.006, offset=0.0, i_Brick_Width=1.35, i_Row_Height=1.35)
    base = n.mix(n.ramp(wet, (.42, .010), (.62, .035)), (.010, .012, .018), (.16, .17, .20))
    base = n.mix(tile, base, (.002, .002, .003))
    height = n.math("SUBTRACT", n.math("MULTIPLY", grit, .15), n.math("MULTIPLY", tile, 1.0))
    n.surface(n.add("ShaderNodeBsdfPrincipled", i_Base_Color=base, i_Roughness=rough, i_Coat_Weight=.4, i_Coat_Roughness=.05,
                    i_Normal=n.add("ShaderNodeBump", i_Strength=.35, i_Distance=.004, i_Height=height)))
    M["deck"] = m
    # lava: dark crust, glowing cracks, slowly flowing
    m, n = material("lava")
    at = n.add("ShaderNodeNewGeometry")
    w = n.add("ShaderNodeValue")
    w.node.name = "time"
    warp = n.add("ShaderNodeTexNoise", out=1, i_W=w, noise_dimensions="4D", i_Vector=at, i_Scale=1.6, i_Detail=3.0)
    push = n.add("ShaderNodeVectorMath", operation="MULTIPLY_ADD", i_0=warp, i_1=(.55, .55, .55), i_2=at)
    crack = n.add("ShaderNodeTexVoronoi", feature="DISTANCE_TO_EDGE", i_Vector=push, i_Scale=2.3)
    heat = n.add("ShaderNodeTexNoise", i_W=w, noise_dimensions="4D", i_Vector=at, i_Scale=2.2, i_Detail=4.0)
    f = n.math("ADD", n.math("MULTIPLY", crack, 2.4), n.math("MULTIPLY", n.math("SUBTRACT", .5, heat), .9))
    c = n.ramp(f, (.02, (1.0, .42, .04)), (.12, (1.0, .10, .003)), (.30, (.30, .010, .001)), (.55, (.02, .003, .002)))
    n.surface(n.add("ShaderNodeEmission", i_Color=c, i_Strength=3.4))
    M["lava"] = m
    # office windows, from the place on the wall
    m, n = material("tower")
    g = n.t.nodes.new("ShaderNodeNewGeometry")
    xyz, nor = n.t.nodes.new("ShaderNodeSeparateXYZ"), n.t.nodes.new("ShaderNodeSeparateXYZ")
    n.t.links.new(g.outputs["Position"], xyz.inputs[0])
    n.t.links.new(g.outputs["Normal"], nor.inputs[0])
    side = n.math("GREATER_THAN", n.math("ABSOLUTE", nor.outputs[0]), .5)
    u = n.add("ShaderNodeMix", i_0=side, i_2=xyz.outputs[0], i_3=xyz.outputs[1])
    a, b = n.math("DIVIDE", u, 1.25), n.math("DIVIDE", xyz.outputs[2], 2.1)
    cell = n.add("ShaderNodeCombineXYZ", i_X=n.math("FLOOR", a), i_Y=n.math("FLOOR", b), i_Z=n.add("ShaderNodeObjectInfo", out=5))
    noise = n.t.nodes.new("ShaderNodeTexWhiteNoise")
    n.t.links.new(cell, noise.inputs[0])
    inside = n.math("MULTIPLY", n.math("LESS_THAN", n.math("ABSOLUTE", n.math("SUBTRACT", n.math("FRACT", a), .5)), .36), n.math("LESS_THAN", n.math("ABSOLUTE", n.math("SUBTRACT", n.math("FRACT", b), .5)), .30))
    upright = n.math("LESS_THAN", n.math("ABSOLUTE", nor.outputs[2]), .5)
    lit = n.math("MULTIPLY", n.math("MULTIPLY", inside, upright), n.math("GREATER_THAN", noise.outputs[0], .78))
    c = n.ramp(n.math("FRACT", n.math("MULTIPLY", noise.outputs[0], 37.0)), (0, (1.0, .55, .22)), (.6, (1.0, .78, .50)), (.9, (.45, .70, 1.0)))
    n.surface(fogged(n, n.add("ShaderNodeBsdfPrincipled", i_Base_Color=(.035, .04, .06), i_Roughness=.3, i_Metallic=.3, i_Emission_Color=c, i_Emission_Strength=n.math("MULTIPLY", lit, .7))))
    M["tower"] = m
    # the blurred disc of a turning propeller
    m, n = material("blur")
    how = n.add("ShaderNodeAttribute", out=2, attribute_type="OBJECT", attribute_name="fast")
    away = n.add("ShaderNodeVectorMath", out=1, operation="LENGTH", i_0=n.add("ShaderNodeTexCoord", out=3))
    ring = n.math("ADD", n.math("MULTIPLY", n.math("SINE", n.math("MULTIPLY", away, 260.0)), .12), .30)
    xy = n.t.nodes.new("ShaderNodeSeparateXYZ")
    n.t.links.new(n.add("ShaderNodeTexCoord", out=3), xy.inputs[0])
    wings = n.math("POWER", n.math("ABSOLUTE", n.math("COSINE", n.math("ARCTAN2", xy.outputs[1], xy.outputs[0]))), 7.0)
    ring = n.math("MULTIPLY", ring, n.math("ADD", .62, n.math("MULTIPLY", wings, 1.1)))
    n.surface(n.add("ShaderNodeMixShader", i_0=n.math("MULTIPLY", how, ring), i_1=n.add("ShaderNodeBsdfTransparent"),
                    i_2=n.add("ShaderNodeBsdfPrincipled", i_Base_Color=(.75, .82, .95), i_Roughness=.35, i_Emission_Color=(.4, .6, 1.0), i_Emission_Strength=.12)))
    m.surface_render_method = "BLENDED"
    M["blur"] = m
    # light trails: bright at the robot, fading behind it
    for name, colour in (("trail_l", (.05, .55, 1.0)), ("trail_r", (1.0, .22, .02))):
        m, n = material(name)
        f = n.add("ShaderNodeAttribute", out=2, attribute_name="fade")
        n.surface(n.add("ShaderNodeMixShader", i_0=f, i_1=n.add("ShaderNodeBsdfTransparent"), i_2=n.add("ShaderNodeEmission", i_Color=colour, i_Strength=3.2)))
        m.surface_render_method = "BLENDED"
        M[name] = m
    m, n = material("spark")
    n.surface(n.add("ShaderNodeEmission", i_Color=(1.0, .34, .05), i_Strength=5.0))
    M["spark"] = m
    m, n = material("confetti")
    c = n.add("ShaderNodeAttribute", attribute_name="colour")
    n.surface(n.add("ShaderNodeBsdfPrincipled", i_Base_Color=c, i_Roughness=.35, i_Emission_Color=c, i_Emission_Strength=.35))
    M["confetti"] = m
    return M


# ---- shapes
def link(o, parent=None):
    bpy.context.scene.collection.objects.link(o)
    if parent:
        o.parent = parent
    return o


def mesh(name, verts, faces, mat):
    me = bpy.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    me.materials.append(mat)
    return me


def cube(name, size, mat, bevel=.0):
    x, y, z = (s / 2 for s in size)
    v = [(a * x, b * y, c * z) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
    o = bpy.data.objects.new(name, mesh(name, v, [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)], mat))
    if bevel:
        b = o.modifiers.new("bevel", "BEVEL")
        b.width, b.segments = min(bevel, min(size) * .3), 3
    return link(o)


def tube(name, radius, half, mat, round_ends=False, sides=24):
    v, f = [], []
    levels = [(-half, radius), (half, radius)]
    if round_ends:
        levels = [(-half - radius * math.sin(a), radius * math.cos(a)) for a in (1.4, 1.0, .5)] + levels + [(half + radius * math.sin(a), radius * math.cos(a)) for a in (.5, 1.0, 1.4)]
    for z, r in levels:
        v += [(r * math.cos(2 * math.pi * i / sides), r * math.sin(2 * math.pi * i / sides), z) for i in range(sides)]
    for k in range(len(levels) - 1):
        f += [(k * sides + i, k * sides + (i + 1) % sides, (k + 1) * sides + (i + 1) % sides, (k + 1) * sides + i) for i in range(sides)]
    f += [tuple(reversed(range(sides))), tuple(range(len(v) - sides, len(v)))]
    me = mesh(name, v, f, mat)
    me.shade_smooth()
    me.set_sharp_from_angle(angle=math.radians(40))
    return link(bpy.data.objects.new(name, me))


def stl(name, mat, mirror=False):
    """One part of the robot from FreeCAD, with softened edges that catch the light."""
    key = name + ("_r" if mirror else "")
    if key not in bpy.data.meshes:
        raw = np.fromfile(os.path.join(CAD, name + ".stl"), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), offset=84)
        v = raw["v"].reshape(-1, 3) * .001
        if mirror:
            v = v * (1, -1, 1)
        v, back = np.unique(v.round(6), axis=0, return_inverse=True)
        f = back.reshape(-1, 3)
        if mirror:
            f = f[:, ::-1]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
        me = bpy.data.meshes.new(key)
        me.from_pydata(v.tolist(), [], f.tolist())
        me.validate()
        me.shade_smooth()
        me.set_sharp_from_angle(angle=math.radians(28))
        me.materials.append(mat)
    o = bpy.data.objects.new(key, bpy.data.meshes[key])
    if name.split("_")[0] in ("body", "thigh", "shin", "upper", "fore"):
        b = o.modifiers.new("bevel", "BEVEL")
        b.width, b.segments, b.limit_method, b.angle_limit, b.harden_normals = .0012, 2, "ANGLE", math.radians(50), True
    return link(o)


# ---- the world
def sky():
    w = bpy.data.worlds.new("evening")
    bpy.context.scene.world = w
    w.use_nodes = True
    n = Nodes(w.node_tree)
    way = n.add("ShaderNodeTexCoord", out=0)
    z = n.add("ShaderNodeSeparateXYZ", out=2, i_Vector=way)
    base = n.ramp(n.math("ADD", n.math("MULTIPLY", z, .9), .10), (.0, (.10, .045, .12)), (.09, HORIZON), (.15, (.80, .13, .09)), (.26, SUNSET), (.45, (.055, .035, .16)), (.92, (.022, .030, .11)))
    s = math.radians(SUN)
    sun = Vector((math.cos(s), math.sin(s), .075)).normalized()
    near = n.add("ShaderNodeVectorMath", out=1, operation="DOT_PRODUCT", i_0=way, i_1=tuple(sun))
    away = n.math("MAXIMUM", near, 0.0)
    halo = n.math("ADD", n.math("MULTIPLY", n.math("POWER", away, 14.0), .34), n.math("MULTIPLY", n.math("POWER", away, 160.0), 1.6))
    disc = n.math("MULTIPLY", n.math("GREATER_THAN", near, .99978), 40.0)
    away_side = n.math("ADD", .38, n.math("MULTIPLY", n.math("ADD", near, 1.0), .36))                  # darker opposite the sun
    flat = n.add("ShaderNodeVectorMath", operation="MULTIPLY", i_0=way, i_1=(1.0, 1.0, 7.0))
    cloud = n.ramp(n.add("ShaderNodeTexNoise", i_Vector=flat, i_Scale=2.1, i_Detail=7.0, i_Roughness=.56), (.50, 0.0), (.72, 1.0))
    band = n.math("MULTIPLY", cloud, n.ramp(z, (.02, 0.0), (.10, .75), (.55, .15)))
    c = n.mix(band, base, n.mix(n.math("POWER", away, 3.0), (.16, .06, .15), (1.5, .50, .24)))
    glow = n.add("ShaderNodeVectorMath", out=0, operation="SCALE", i_0=(1.0, .50, .22), i_Scale=n.math("ADD", halo, disc))
    c = n.add("ShaderNodeVectorMath", operation="ADD", i_0=n.add("ShaderNodeVectorMath", operation="SCALE", i_0=c, i_Scale=away_side), i_1=glow)
    n.add("ShaderNodeOutputWorld", i_Surface=n.add("ShaderNodeBackground", i_Color=c, i_Strength=.85))
    o = bpy.data.lights.new("sun", "SUN")
    o.energy, o.color, o.angle = 4.2, (1.0, .50, .24), .02
    o = link(bpy.data.objects.new("sun", o))
    o.rotation_euler = Vector((math.cos(s), math.sin(s), .16)).to_track_quat("Z", "Y").to_euler()


def city(M, end):
    rng = random.Random(7)
    base = mesh("tower", [(a / 2, b / 2, c) for a in (-1, 1) for b in (-1, 1) for c in (0, 1)], [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (1, 5, 7, 3)], M["tower"])
    step = 21
    for ix in range(-10, 27):
        for iy in range(-13, 23):
            x, y = ix * step + rng.uniform(-5, 5), iy * step + rng.uniform(-5, 5)
            far = max(abs(y) - 8, 0, -x - 10, x - end - 12)
            if rng.random() < .16:
                continue
            top = -30 - rng.random() * 24 if far < 80 else -30 + rng.random() ** 2.0 * min(60, 18 + (far - 80) * .22)
            o = link(bpy.data.objects.new("tower", base))
            o.location, o.scale = (x, y, -85), (rng.uniform(9, 15), rng.uniform(9, 15), 85 + top)
    m, n = material("ground")
    n.surface(fogged(n, n.add("ShaderNodeEmission", i_Color=(.25, .10, .09), i_Strength=.4)))
    o = link(bpy.data.objects.new("ground", mesh("ground", [(-900, -900, -84), (1100, -900, -84), (1100, 1200, -84), (-900, 1200, -84)], [(0, 1, 2, 3)], m)))


def deck(M, d):
    """The track hangs between two rows of lights, high over the city."""
    a, b, (l0, l1) = -4.0, d["end"] + 5.0, d["lava"]
    for x0, x1 in ((a, l0), (l1, b)):
        o = cube("deck", (x1 - x0, WIDE, .5), M["deck"], .02)
        o.location = (x0 + x1) / 2, 0, -.25
    o = cube("lava bed", (l1 - l0, WIDE, .4), M["black"])
    o.location = (l0 + l1) / 2, 0, -.40
    for s in (-1, 1):
        o = cube("edge", (b - a, .05, .05), M["cyan"])
        o.location = (a + b) / 2, s * (WIDE / 2 + .03), -.03
        o = cube("rail", (b - a, .10, .34), M["steel"], .02)
        o.location = (a + b) / 2, s * (WIDE / 2 + .02), -.27
    x0, x1 = d["jet"], d["places"]["door"]                  # small lights beside the fast part: they show how quickly it goes by
    for i in range(int((x1 - x0) / 1.75) + 3):
        for s in (-1, 1):
            o = cube("post", (.05, .05, .42), M["cyan"] if i % 4 else M["amber"])
            o.location = x0 - 1 + 1.75 * i, s * (WIDE / 2 - .06), .21
    for x in range(int(a) + 6, int(b), 14):
        o = cube("pillar", (1.1, 1.6, 90), M["wall"], .05)
        o.location = x, 0, -45.5


def obstacles(M, d):
    """Exactly the shapes of the simulator, at the same places. Returns what moves, and what turns green."""
    moving, turns = {}, {}
    for name in ("door", "arm"):
        moving[name] = link(bpy.data.objects.new(name, None))
    skins = dict(orange="neon", ramp="amber", white="steel", wall="wall", dark="black", step="step", hub="black", lava="lava")
    for t in d["things"]:
        if t["colour"] == "track":
            continue
        size, name = t["size"], t["name"] or "paint"
        if name.startswith("rings") and not name.endswith("post"):
            continue
        thin = t["kind"] == "box" and size[2] < .0025
        skin = M[skins[t["colour"]]]
        if thin and t["colour"] == "white":
            skin = M["line"]
        if name.startswith("finish") and t["colour"] == "white":
            skin = M["chalk"]
        if t["kind"] == "box":
            o = cube(name, [2 * s for s in size], skin, 0 if thin else .015)
        else:
            o = tube(name, size[0], size[1], skin, t["kind"] == "capsule")
        o.location, o.rotation_mode, o.rotation_quaternion = t["pos"], "QUATERNION", t["quat"]
        if t["colour"] == "lava":
            o.scale.y, o.location.z = WIDE / (2 * size[1]), -.06
        elif thin:
            o.location.z += .003
        if t["body"]:
            o.parent = moving[t["body"]]
        if t["colour"] == "orange":
            o["done"] = 0.0
            turns.setdefault(name.split("_")[0], []).append(o)
        if t["name"].startswith(("floor", "podium")):               # a light strip round every platform
            x, y, z = size
            for s in (-1, 1):
                for wide, at in (((2 * x, .025, .025), (0, s * (y + .008), z - .05)), ((.025, 2 * y, .025), (s * (x + .008), 0, z - .05))):
                    e = cube("strip", wide, M["cyan"])
                    e.location = Vector(t["pos"]) + Vector(at)
    for x, y, z, tilt in d["rings"]:
        u, v, f = 96, 14, []
        pts = [((1.04 + .04 * math.cos(b)) * math.cos(a), (1.04 + .04 * math.cos(b)) * math.sin(a), .04 * math.sin(b)) for a in np.linspace(0, 2 * math.pi, u, False) for b in np.linspace(0, 2 * math.pi, v, False)]
        f = [(i * v + j, ((i + 1) % u) * v + j, ((i + 1) % u) * v + (j + 1) % v, i * v + (j + 1) % v) for i in range(u) for j in range(v)]
        me = mesh("ring", pts, f, M["neon"])
        me.shade_smooth()
        o = link(bpy.data.objects.new("ring", me))
        o.location, o.rotation_euler, o["done"] = (x, y, z), (0, math.pi / 2 - math.radians(tilt), 0), 0.0
        turns.setdefault("rings", []).append(o)
    x0, x1 = d["lava"]
    lamp = bpy.data.lights.new("lava light", "AREA")
    lamp.energy, lamp.color, lamp.shape, lamp.size, lamp.size_y = 260, (1.0, .22, .03), "RECTANGLE", x1 - x0, WIDE * .8
    o = link(bpy.data.objects.new("lava light", lamp))
    o.location, o.rotation_euler = ((x0 + x1) / 2, 0, .02), (math.pi, 0, 0)
    return moving, turns


def robot(M, d):
    """Every part hangs on an empty that follows the simulator."""
    bones, blades = {}, []
    for name in d["parts"]:
        e = bones[name] = link(bpy.data.objects.new(name, None))
        e.rotation_mode = "QUATERNION"
        for part, colour, _ in d["looks"][name]:
            stl(part, M[colour], name.startswith("R_")).parent = e
    for k, b in enumerate(d["blades"]):
        o = stl("propeller", M["white"])
        o.parent, o.location = bones["pack"], b["pos"]
        disc = tube(f"disc{k}", d["disc"] - .004, .0006, M["blur"], sides=48)
        disc.parent, disc.location = bones["pack"], b["pos"]
        disc["fast"] = 0.0
        disc.visible_shadow = False
        blades.append((o, disc, math.radians(b["turn"])))
    return bones, blades


def lamps():
    """Lights that travel with the robot: a cool one from the camera's side, a warm one from behind."""
    out = link(bpy.data.objects.new("lamps", None))
    for name, at, power, colour, size in (("key", (-1.6, -2.6, 2.4), 150, (.80, .88, 1.0), 1.6), ("fill", (2.6, -2.2, .6), 26, (1.0, .62, .48), 1.4), ("rim", (.8, 2.8, 2.2), 120, (1.0, .48, .22), .8)):
        l = bpy.data.lights.new(name, "AREA")
        l.energy, l.color, l.size, l.shape, l.specular_factor = power, colour, size, "DISK", .0    # no lamp shapes mirrored in the wet deck
        o = link(bpy.data.objects.new(name, l), out)
        o.location = at
        o.rotation_euler = Vector(at).to_track_quat("Z", "Y").to_euler()
    return out


def settings(size, samples, fps=30):
    s = bpy.context.scene
    s.render.engine = "BLENDER_EEVEE"
    s.render.resolution_x, s.render.resolution_y, s.render.fps = *size, fps
    s.eevee.taa_render_samples = samples
    s.eevee.use_raytracing = True
    s.eevee.use_shadows = True
    s.eevee.use_fast_gi = True
    s.eevee.fast_gi_method = "GLOBAL_ILLUMINATION"
    s.render.use_motion_blur, s.render.motion_blur_shutter = True, .5
    s.eevee.motion_blur_steps = 1
    s.render.use_persistent_data = True
    s.view_settings.view_transform = "AgX"
    s.view_settings.look = "AgX - Punchy"
    s.view_settings.exposure = .3
    s.render.image_settings.file_format = "PNG"
    s.render.image_settings.color_depth = "8"


def build(size=(1280, 720), samples=32):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    with open(os.path.join(HERE, "course.json")) as f:
        d = json.load(f)
    M = materials()
    sky()
    city(M, d["end"])
    deck(M, d)
    moving, turns = obstacles(M, d)
    bones, blades = robot(M, d)
    settings(size, samples)
    cam = link(bpy.data.objects.new("camera", bpy.data.cameras.new("camera")))
    cam.rotation_mode = "QUATERNION"
    cam.data.clip_start, cam.data.clip_end = .05, 1500
    bpy.context.scene.camera = cam
    return dict(d=d, M=M, moving=moving, turns=turns, bones=bones, blades=blades, lamps=lamps(), cam=cam)
