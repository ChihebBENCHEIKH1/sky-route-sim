"""Rebuilds the island, the CAD drone and a recorded flight in Blender, then renders frames or reports where things are.

Runs inside Blender 4.5, started by render.py and verify_replay.py:
    blender -b --factory-startup --python blender/scene.py -- SHOT --frames 0:125 --out FOLDER [--width 1920] [--samples 16]
    blender -b --factory-startup --python blender/scene.py -- SHOT --frames 0:225:25 --report FILE

Nothing here is made up about the flight: position, attitude, propeller angles, fog, wind, parachute and obstacles come from the log.
"""
import argparse
import json
import random
import sys
from math import ceil, cos, pi, radians, sin, sqrt
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import storyboard as board  # noqa: E402

ROOT = HERE.parent
FOG_THINNER = 4.0             # fog is drawn this many times thinner than logged, or the drone itself would be invisible from the camera
CLEAR = 1 / 12000            # the little haze that a clear day has
FOG = (0.70, 0.76, 0.82)
SEE_BLADES_BELOW = 700        # rpm: slower than this you see blades, faster a disc
COLOURS = {"carbon": (0.020, 0.020, 0.024), "aluminium": (0.62, 0.65, 0.69), "plastic (ASA, printed)": (0.90, 0.22, 0.03), "plastic (ABS, formed)": (0.86, 0.88, 0.90),
           "rubber": (0.03, 0.03, 0.03), "motor": (0.03, 0.035, 0.045), "propeller": (0.02, 0.02, 0.022), "battery": (0.03, 0.09, 0.28), "electronics": (0.02, 0.16, 0.07),
           "parachute": (0.75, 0.04, 0.03), "sensor": (0.02, 0.02, 0.03), "parcel": (0.50, 0.29, 0.13)}
METAL = {"aluminium": 0.9, "motor": 0.6}


# ---- Materials. Every one ends in the same fog node, so one number changes the weather everywhere ----

def fog_group():
    g = bpy.data.node_groups.new("Fog", "ShaderNodeTree")
    g.interface.new_socket("Surface", in_out="INPUT", socket_type="NodeSocketShader")
    g.interface.new_socket("Surface", in_out="OUTPUT", socket_type="NodeSocketShader")
    n, link = g.nodes, g.links.new
    start, end = n.new("NodeGroupInput"), n.new("NodeGroupOutput")
    camera, dense, power, one, mix, glow = n.new("ShaderNodeCameraData"), n.new("ShaderNodeValue"), n.new("ShaderNodeMath"), n.new("ShaderNodeMath"), n.new("ShaderNodeMixShader"), n.new("ShaderNodeEmission")
    dense.name = "Dense"
    power.operation, one.operation = "MULTIPLY", "EXPONENT"
    glow.name, glow.inputs["Color"].default_value = "Glow", (*FOG, 1)
    link(camera.outputs["View Distance"], power.inputs[0])
    link(dense.outputs[0], power.inputs[1])                  # a negative number
    link(power.outputs[0], one.inputs[0])                    # share of light that comes through
    link(one.outputs[0], mix.inputs[0])
    link(glow.outputs[0], mix.inputs[1])
    link(start.outputs[0], mix.inputs[2])
    link(mix.outputs[0], end.inputs[0])
    return g


def material(name, colour, rough=0.7, metal=0.0, fog=True, glow=0.0, alpha=1.0):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    m.diffuse_color = (*colour, 1)
    nodes = m.node_tree.nodes
    bsdf = next(n for n in nodes if n.type == "BSDF_PRINCIPLED")
    out = next(n for n in nodes if n.type == "OUTPUT_MATERIAL")
    bsdf.inputs["Base Color"].default_value = (*colour, 1)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["Alpha"].default_value = alpha
    if glow:
        bsdf.inputs["Emission Color"].default_value = (*colour, 1)
        bsdf.inputs["Emission Strength"].default_value = glow
    if alpha < 1:
        m.surface_render_method = "BLENDED"
        m.use_transparent_shadow = True
    if fog:
        f = nodes.new("ShaderNodeGroup")
        f.node_tree = bpy.data.node_groups["Fog"]
        m.node_tree.links.new(bsdf.outputs[0], f.inputs[0])
        m.node_tree.links.new(f.outputs[0], out.inputs["Surface"])
    return m, bsdf


def calculate(tree, operation, a, b=None, c=None):
    n = tree.nodes.new("ShaderNodeMath")
    n.operation = operation
    for socket, value in zip(n.inputs, (a, b, c)):
        if value is None:
            continue
        if isinstance(value, (int, float)):
            socket.default_value = value
        else:
            tree.links.new(value, socket)
    return n.outputs[0]


def facade():
    """Walls with whole windows. The mesh gives the number of windows and floors as texture coordinates; roofs have none."""
    m, bsdf = material("Buildings", (0.8, 0.8, 0.8), 0.8)
    t = m.node_tree
    uv, tint, split = t.nodes.new("ShaderNodeUVMap"), t.nodes.new("ShaderNodeAttribute"), t.nodes.new("ShaderNodeSeparateXYZ")
    tint.attribute_name = "tint"
    t.links.new(uv.outputs[0], split.inputs[0])
    across, floor = split.outputs[0], split.outputs[1]
    inside = None
    for value, low, high in ((across, 0.22, 0.78), (floor, 0.32, 0.80)):
        part = calculate(t, "FRACT", value)
        both = calculate(t, "MULTIPLY", calculate(t, "GREATER_THAN", part, low), calculate(t, "LESS_THAN", part, high))
        inside = both if inside is None else calculate(t, "MULTIPLY", inside, both)
    window = calculate(t, "MULTIPLY", inside, calculate(t, "GREATER_THAN", floor, 0.0))
    mix = t.nodes.new("ShaderNodeMix")
    mix.data_type = "RGBA"
    t.links.new(window, mix.inputs["Factor"])
    a, b = [s for s in mix.inputs if s.type == "RGBA"]
    t.links.new(tint.outputs["Color"], a)
    b.default_value = (0.045, 0.085, 0.13, 1)
    t.links.new(next(s for s in mix.outputs if s.type == "RGBA"), bsdf.inputs["Base Color"])
    t.links.new(calculate(t, "SUBTRACT", 0.85, calculate(t, "MULTIPLY", window, 0.65)), bsdf.inputs["Roughness"])
    return m


def water():
    m, bsdf = material("Sea", (0.012, 0.10, 0.15), 0.18)
    t = m.node_tree
    noise, bump, place = t.nodes.new("ShaderNodeTexNoise"), t.nodes.new("ShaderNodeBump"), t.nodes.new("ShaderNodeNewGeometry")
    noise.inputs["Scale"].default_value, noise.inputs["Detail"].default_value = 0.12, 4
    bump.inputs["Strength"].default_value, bump.inputs["Distance"].default_value = 0.35, 1.2
    t.links.new(place.outputs["Position"], noise.inputs["Vector"])
    t.links.new(noise.outputs[0], bump.inputs["Height"])
    t.links.new(bump.outputs[0], bsdf.inputs["Normal"])
    return m


def patchy(name, a, b, scale):
    """A surface with soft patches of two colours: grass, sand."""
    m, bsdf = material(name, a, 0.95)
    t = m.node_tree
    noise, mix, place = t.nodes.new("ShaderNodeTexNoise"), t.nodes.new("ShaderNodeMix"), t.nodes.new("ShaderNodeNewGeometry")
    noise.inputs["Scale"].default_value, noise.inputs["Detail"].default_value = scale, 5
    mix.data_type = "RGBA"
    t.links.new(place.outputs["Position"], noise.inputs["Vector"])
    t.links.new(noise.outputs[0], mix.inputs["Factor"])
    for socket, colour in zip([s for s in mix.inputs if s.type == "RGBA"], (a, b)):
        socket.default_value = (*colour, 1)
    t.links.new(next(s for s in mix.outputs if s.type == "RGBA"), bsdf.inputs["Base Color"])
    return m


# ---- Shapes ----

def add(name, points, faces, mat, parent=None, smooth=False):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata([tuple(p) for p in points], [], [tuple(f) for f in faces])
    mesh.materials.append(mat)
    if smooth:
        mesh.shade_smooth()
    o = bpy.data.objects.new(name, mesh)
    o.parent = parent
    bpy.context.collection.objects.link(o)
    return o


def counterclockwise(ring):
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))
    return ring if area > 0 else ring[::-1]


def flat(name, rings, z, mat):
    points, faces = [], []
    for ring in rings:
        ring = counterclockwise([tuple(p[:2]) for p in ring])
        faces.append(range(len(points), len(points) + len(ring)))
        points += [(x, y, z) for x, y in ring]
    return add(name, points, faces, mat)


def prism(name, ring, low, high, mat):
    ring = counterclockwise([tuple(p) for p in ring])
    n = len(ring)
    points = [(*p, low) for p in ring] + [(*p, high) for p in ring]
    faces = [range(n - 1, -1, -1), range(n, 2 * n)] + [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    return add(name, points, faces, mat)


def disc(radius, z=0.0, n=48, x=0.0, y=0.0):
    return [(x + radius * cos(2 * pi * i / n), y + radius * sin(2 * pi * i / n), z) for i in range(n)]


def ribbon(line, width):
    """A flat strip along a line of two or more points."""
    line = np.array(line, float)[:, :2]
    out = []
    for a, b in zip(line, line[1:]):
        d = (b - a) / max(np.linalg.norm(b - a), 1e-9)
        side = np.array([-d[1], d[0]]) * width / 2
        out.append([a - side, b - side, b + side, a + side])
    return out


def tube(name, points, radius, mat, shadow=False):
    c = bpy.data.curves.new(name, "CURVE")
    c.dimensions, c.bevel_depth, c.bevel_resolution = "3D", radius, 2
    s = c.splines.new("POLY")
    s.points.add(len(points) - 1)
    for p, q in zip(s.points, points):
        p.co = (*q, 1)
    c.materials.append(mat)
    o = bpy.data.objects.new(name, c)
    o.visible_shadow = shadow
    bpy.context.collection.objects.link(o)
    return o


def buildings(items):
    """One mesh for all. Roofs are sunk a little behind a low wall, inside the height that the simulator knows."""
    R = random.Random(3)
    walls = [(0.80, 0.74, 0.64), (0.72, 0.58, 0.46), (0.85, 0.83, 0.78), (0.62, 0.66, 0.70), (0.78, 0.66, 0.55), (0.66, 0.48, 0.38), (0.88, 0.86, 0.84)]
    points, faces, uvs, tints = [], [], [], []
    for b in items:
        ring, h = counterclockwise([tuple(p) for p in b["polygon"]]), b["height"]
        n, base = len(ring), len(points)
        cx, cy = sum(p[0] for p in ring) / n, sum(p[1] for p in ring) / n
        size = min(sqrt((p[0] - cx) ** 2 + (p[1] - cy) ** 2) for p in ring)
        inner = [(cx + (x - cx) * (1 - 0.5 / size), cy + (y - cy) * (1 - 0.5 / size)) for x, y in ring]
        sunk = h - min(0.8, h / 5)
        points += [(x, y, z) for r, z in ((ring, -0.4), (ring, h), (inner, h), (inner, sunk)) for x, y in r]
        wall = R.choice(walls if h < 30 else [(0.55, 0.62, 0.68), (0.70, 0.72, 0.74), (0.50, 0.55, 0.60)])
        wall = [c * R.uniform(0.85, 1.05) for c in wall]
        roof = [0.42 * R.uniform(0.7, 1.2)] * 3
        floors = max(1, round(h / 3.4))
        for i in range(n):
            j = (i + 1) % n
            length = sqrt((ring[i][0] - ring[j][0]) ** 2 + (ring[i][1] - ring[j][1]) ** 2)
            many = max(1, round(length / 3.0))
            faces.append((base + i, base + j, base + n + j, base + n + i))
            uvs += [(0, 0.001), (many, 0.001), (many, floors), (0, floors)]
            tints.append(wall)
            for low, high in ((n, 2 * n), (2 * n, 3 * n)):
                faces.append((base + low + i, base + low + j, base + high + j, base + high + i))
                uvs += [(0, -1)] * 4
                tints.append(wall)
        faces.append(tuple(range(base + 3 * n, base + 4 * n)))
        uvs += [(0, -1)] * n
        tints.append(roof)
    o = add("Buildings", points, faces, facade())
    layer = o.data.uv_layers.new(name="UVMap")
    layer.data.foreach_set("uv", np.array(uvs, "f4").ravel())
    tint = o.data.attributes.new("tint", "FLOAT_COLOR", "FACE")
    tint.data.foreach_set("color", np.array([(*c, 1) for c in tints], "f4").ravel())
    return o


def island(ground):
    s = ground["scenery"]
    shore = [tuple(p) for p in s["shore"][0]]
    flat("Sea floor", [[(-9000, -9000), (9000, -9000), (9000, 9000), (-9000, 9000)]], -3.0, water())
    sand = patchy("Sand", (0.62, 0.50, 0.33), (0.74, 0.63, 0.46), 0.05)
    n = len(shore)
    wide = [(x * 1.035, y * 1.035, -3.2) for x, y in shore] + [(x, y, -0.45) for x, y in shore]
    add("Beach", wide, [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)], sand, smooth=True)
    flat("Land", [shore], -0.45, patchy("Land", (0.24, 0.27, 0.13), (0.36, 0.34, 0.20), 0.02))
    paved = material("Pavement", (0.42, 0.41, 0.39), 0.9)[0]
    asphalt = material("Asphalt", (0.075, 0.078, 0.085), 0.85)[0]
    white = material("White paint", (0.8, 0.8, 0.78), 0.7)[0]
    flat("Pavements", [r for line in s["road"] for r in ribbon(line, 13)], -0.40, paved)
    flat("Roads", [r for line in s["road"] for r in ribbon(line, 8)], -0.34, asphalt)
    dashes = []
    for line in s["road"]:
        a, b = np.array(line[0][:2]), np.array(line[-1][:2])
        length = np.linalg.norm(b - a)
        for k in range(int(length // 9)):
            dashes += ribbon([a + (b - a) * (k * 9 + 2) / length, a + (b - a) * (k * 9 + 6) / length], 0.25)
    flat("Dashes", dashes, -0.29, white)
    flat("Parks", s["park"], -0.24, patchy("Grass", (0.10, 0.20, 0.045), (0.17, 0.30, 0.07), 0.12))
    flat("Lake", s["water"], -0.18, water())
    buildings(ground["buildings"])
    trees(s["tree"])
    concrete, orange = material("Concrete", (0.33, 0.34, 0.35), 0.9)[0], material("Pad paint", (0.95, 0.35, 0.05), 0.6)[0]
    for name, p in ground["places"].items():
        x, y, pad = p["x"], p["y"], p["kind"] == "pad"
        size = 6.0 if pad else 4.0
        add(name, disc(size, 0, x=x, y=y) + disc(size, -0.5, x=x, y=y), [range(48)] + [(i + 48, (i + 1) % 48 + 48, (i + 1) % 48, i) for i in range(48)], concrete if pad else white)
        if not pad:
            add(name + " middle", disc(size - 0.5, 0.004, x=x, y=y), [range(48)], bpy.data.materials["Grass"])
        else:
            outer, inner = disc(5.4, 0.006, x=x, y=y), disc(4.9, 0.006, x=x, y=y)
            add(name + " ring", outer + inner, [(i, (i + 1) % 48, 48 + (i + 1) % 48, 48 + i) for i in range(48)], orange)
            flat(name + " H", [[(x - 1.5, y - 2), (x - 0.9, y - 2), (x - 0.9, y + 2), (x - 1.5, y + 2)], [(x + 0.9, y - 2), (x + 1.5, y - 2), (x + 1.5, y + 2), (x + 0.9, y + 2)],
                               [(x - 0.9, y - 0.3), (x + 0.9, y - 0.3), (x + 0.9, y + 0.3), (x - 0.9, y + 0.3)]], 0.006, white)
    red = material("No-fly zone", (0.95, 0.05, 0.04), 0.9, fog=False, glow=0.6, alpha=0.16)[0]
    edge = material("No-fly edge", (1.0, 0.10, 0.06), 0.9, fog=False, glow=2.0)[0]
    for zone in ground["no_fly"]:
        prism(zone["name"], zone["polygon"], 0.1, 60, red)
        for z in (0.5, 60):
            tube(zone["name"] + f" edge {z}", [(*p, z) for p in zone["polygon"] + zone["polygon"][:1]], 0.5, edge)


def trees(places):
    leaf = [material(f"Leaves {i}", c, 0.95)[0] for i, c in enumerate(((0.06, 0.16, 0.04), (0.10, 0.21, 0.05), (0.15, 0.22, 0.06)))]
    bark = material("Bark", (0.13, 0.08, 0.05), 0.95)[0]
    kinds, R = [], random.Random(5)
    for i in range(3):
        bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=3, radius=1)
        crown = bpy.context.object
        for v in crown.data.vertices:
            v.co *= 1 + 0.16 * sin(v.co.x * 5 + i * 2) * cos(v.co.y * 4.3 + i) + 0.10 * sin(v.co.z * 7 + i)
        crown.data.materials.append(leaf[i])
        crown.data.shade_smooth()
        kinds.append(crown.data)
        bpy.data.objects.remove(crown)
    trunk = add("Trunk", disc(0.16, 0, 8) + disc(0.12, 2.4, 8), [(j, (j + 1) % 8, 8 + (j + 1) % 8, 8 + j) for j in range(8)], bark)
    for x, y in places:
        size = R.uniform(1.5, 2.5)
        stem = bpy.data.objects.new("Trunk", trunk.data)
        top = bpy.data.objects.new("Crown", R.choice(kinds))
        stem.location, top.location = (x, y, -0.3), (x, y, 1.6 + size * 0.75)
        top.scale, top.rotation_euler = (size, size, size * R.uniform(0.9, 1.25)), (0, 0, R.uniform(0, 6))
        for o in (stem, top):
            bpy.context.collection.objects.link(o)
    bpy.data.objects.remove(trunk)


class Drone:
    """The CAD parts. Propellers hang on their own axes; a fast one is shown as a disc."""

    def __init__(self, vehicle):
        self.root = bpy.data.objects.new("Drone", None)
        self.root.rotation_mode = "QUATERNION"
        bpy.context.collection.objects.link(self.root)
        mats = {k: material(k, c, {"aluminium": 0.35, "carbon": 0.38, "motor": 0.35}.get(k, 0.5), METAL.get(k, 0.0))[0] for k, c in COLOURS.items()}
        blur, self.blur = material("Spinning", (0.62, 0.66, 0.72), 0.4, fog=False, alpha=0.34)
        self.axles, self.blades, self.discs = {}, {}, {}
        arm, z, n = vehicle["arm_m"], vehicle["rotor_height_m"], vehicle["motors"]
        for i in range(n):
            a = 2 * pi / n * (i + 0.5)
            axle = bpy.data.objects.new(f"Axle {i}", None)
            axle.parent, axle.location = self.root, (arm * cos(a), arm * sin(a), z)
            bpy.context.collection.objects.link(axle)
            self.axles[i] = axle
            self.discs[i] = add(f"Disc {i}", disc(vehicle["rotor_radius_m"]) + disc(0.02), [(j, (j + 1) % 48, 48 + (j + 1) % 48, 48 + j) for j in range(48)], blur, axle)
        with np.load(ROOT / "cad/meshes.npz") as f:
            count = len(f.files) // 3
            for k in range(count):
                name, kind, spins = f[f"{k}/about"]
                points = f[f"{k}/points"].astype(float)
                axle = self.axles.get(int(spins))
                if axle:
                    points = points - np.array(axle.location)
                o = add(name, points, f[f"{k}/triangles"].tolist(), mats[kind], axle or self.root)
                o.data.shade_smooth_by_angle(angle=radians(30)) if hasattr(o.data, "shade_smooth_by_angle") else o.data.set_sharp_from_angle(angle=radians(30))
                if axle:
                    self.blades[int(spins)] = o
        mark = material("Dead motor", (1.0, 0.05, 0.02), 0.5, fog=False, glow=4.0)[0]
        self.marks = {}
        for i, axle in self.axles.items():
            r = vehicle["rotor_radius_m"] + 0.02
            self.marks[i] = tube(f"Mark {i}", disc(r) + disc(r)[:1], 0.006, mark)
            self.marks[i].parent = axle
        # Canopy for the logged fall speed: weight = drag
        size = sqrt(2 * vehicle["mass_kg"] * 9.81 / (1.225 * vehicle["parachute_descent_ms"] ** 2 * 1.4) / pi)
        self.chute = bpy.data.objects.new("Parachute", None)
        bpy.context.collection.objects.link(self.chute)
        self.canopy(size)

    def canopy(self, r):
        red, white, line = material("Canopy red", (0.85, 0.06, 0.03), 0.8)[0], material("Canopy white", (0.9, 0.9, 0.9), 0.8)[0], material("Lines", (0.75, 0.75, 0.75), 0.8)[0]
        gores, rings, high = 16, 8, 2.1
        points, faces = [], []
        for i in range(rings + 1):
            a = radians(12 + 80 * i / rings)
            for j in range(gores * 4):
                bulge = 1 + 0.05 * abs(sin(pi * j / 4)) * sin(a)
                b = 2 * pi * j / gores / 4
                points.append((r * sin(a) * bulge * cos(b), r * sin(a) * bulge * sin(b), high + r * 0.85 * cos(a)))
        n = gores * 4
        for i in range(rings):
            faces += [(i * n + j, (i + 1) * n + j, (i + 1) * n + (j + 1) % n, i * n + (j + 1) % n) for j in range(n)]
        o = add("Canopy", points, faces, red, self.chute, smooth=True)
        o.data.materials.append(white)
        for k, face in enumerate(o.data.polygons):
            face.material_index = (k % n) // 4 % 2
        for j in range(gores):
            b = 2 * pi * j / gores
            t = tube(f"Line {j}", [(0, 0, 0.12), (r * cos(b), r * sin(b), high + 0.02)], 0.004, line)
            t.parent = self.chute

    def pose(self, f, row, health):
        self.root.location = Vector(f["p"][row].tolist())
        self.root.rotation_quaternion = Quaternion(f["q"][row].tolist())
        for i, axle in self.axles.items():
            rpm = float(f["rpm"][row][i])
            fast = rpm > SEE_BLADES_BELOW
            self.blades[i].hide_render, self.discs[i].hide_render = fast, not fast
            axle.rotation_euler = (0, 0, float(f["turns"][row][i]) * 2 * pi)
            self.marks[i].hide_render = float(health[row][i]) > 0.5
        open_ = float(f["chute"][row])
        for o in self.chute.children:
            o.hide_render = open_ <= 0.01
        self.chute.location = self.root.location + self.root.rotation_quaternion @ Vector((0, 0, 0.09))
        fall = Vector((f["wind"][row] - f["v"][row]).tolist())
        self.chute.rotation_mode = "QUATERNION"
        self.chute.rotation_quaternion = Vector((0, 0, 1)).rotation_difference(fall) if fall.length > 0.5 else Quaternion()
        self.chute.scale = (max(0.12, open_), max(0.12, open_), 0.75 + 0.25 * open_)


class Balloon:
    """The surprise obstacle, drawn inside the volume that the simulator puts in the way."""

    def __init__(self, o, since):
        self.since = since
        ring = np.array(o["polygon"])
        self.middle = ring.mean(0)
        r, low, high = np.linalg.norm(ring - self.middle, axis=1).min() * 0.99, o["low"], o["high"]
        yellow, white = material("Balloon", (0.95, 0.55, 0.03), 0.45)[0], material("Balloon stripe", (0.92, 0.92, 0.90), 0.45)[0]
        n, m, half = 48, 24, (high - low) / 2
        points = [(r * sin(pi * i / m) * cos(2 * pi * j / n), r * sin(pi * i / m) * sin(2 * pi * j / n), half * cos(pi * i / m)) for i in range(m + 1) for j in range(n)]
        faces = [(i * n + j, (i + 1) * n + j, (i + 1) * n + (j + 1) % n, i * n + (j + 1) % n) for i in range(m) for j in range(n)]
        self.body = add("Balloon", points, faces, yellow, smooth=True)
        self.body.data.materials.append(white)
        for k, face in enumerate(self.body.data.polygons):
            face.material_index = (k % n) // 4 % 2
        self.body.location = (*self.middle, (low + high) / 2)
        self.rope = tube("Rope", [(*self.middle, 0), (*self.middle, low + 0.1)], 0.03, white, shadow=True)

    def pose(self, t):
        self.body.hide_render = self.rope.hide_render = t < self.since


class Streaks:
    """Short lines that drift exactly with the logged wind around the camera."""
    COUNT, BOX = 170, 26.0

    def __init__(self, f, start):
        R = np.random.default_rng(11)
        self.home = R.uniform(0, self.BOX, (self.COUNT, 3))
        self.drift = np.cumsum(f["wind"] / board.LOG_HZ, axis=0)
        self.start = start
        mat = material("Streaks", (1, 1, 1), 0.5, fog=False, glow=1.2, alpha=0.45)[0]
        self.object = add("Streaks", np.zeros((self.COUNT * 4, 3)), [(4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3) for i in range(self.COUNT)], mat)
        self.object.visible_shadow = False

    def pose(self, f, row, eye):
        wind = f["wind"][row]
        speed = np.linalg.norm(wind)
        self.object.hide_render = speed < 1
        if speed < 1:
            return
        corner = np.array(f["p"][row]) - self.BOX / 2
        centre = corner + (self.home + self.drift[row] - corner) % self.BOX
        along = wind / speed
        toward = np.array(eye) - centre
        toward /= np.linalg.norm(toward, axis=1)[:, None]
        side = np.cross(along, toward)
        side *= 0.016 / np.maximum(np.linalg.norm(side, axis=1), 1e-6)[:, None]
        length = along * speed * 0.055                        # what an eye would smear
        near = np.linalg.norm(np.array(eye) - centre, axis=1) < 2.0
        side[near] = 0
        points = np.stack([centre - length - side, centre + length - side, centre + length + side, centre - length + side], 1)
        self.object.data.vertices.foreach_set("co", points.astype("f4").ravel())
        self.object.data.update()


class Stage:
    def __init__(self, shot, width=1920, samples=16):
        self.shot, self.log = shot, board.log(shot.flight)
        self.rows, self.camera_path = board.rows(shot), board.camera(shot)
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.settings(width, samples)
        self.fog = fog_group()
        self.light()
        island(json.loads((ROOT / "maps/district.json").read_text()))
        m = self.log.manifest
        self.drone = Drone(m["vehicle"])
        begin = next((e["t"] for e in self.log.events if e.get("what") == "obstacle"), 0)
        self.balloons = [Balloon(o, begin) for o in m["obstacles"]]
        self.streaks = Streaks(self.log.frames, self.rows[0]) if shot.streaks else None
        glow = material("Planned route", (0.05, 0.75, 1.0), 0.5, fog=False, glow=3.0)[0]
        if shot.route:
            for leg in m["route"]:
                high = float(np.median(self.log.frames["p"][:, 2]))
                ends = [(*leg[0], 3.0)] + [(*p, high) for p in leg] + [(*leg[-1], 3.0)]
                self.route = tube("Route", ends, 0.9, glow)
        flown = self.log.frames["p"][: self.rows[-1] + 1: 10]
        self.trail = None
        if not shot.route:
            self.trail = tube("Flown", flown.tolist(), 0.014, material("Path flown", (0.05, 0.75, 1.0), 0.5, fog=False, glow=1.6)[0])
            self.trail_rows = len(flown) - 1

    def settings(self, width, samples):
        s = self.scene = bpy.context.scene
        s.render.engine = "BLENDER_EEVEE_NEXT"
        s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = width, width * 9 // 16, 100
        s.render.image_settings.file_format, s.render.image_settings.color_mode, s.render.image_settings.compression = "PNG", "RGB", 15
        s.render.use_persistent_data = True
        s.eevee.taa_render_samples = samples
        s.eevee.use_shadows = True
        s.eevee.shadow_ray_count, s.eevee.shadow_step_count = 1, 4
        s.view_settings.view_transform = "AgX"
        s.view_settings.look = "AgX - Punchy"
        s.view_settings.exposure = 0.35
        c = bpy.data.cameras.new("Camera")
        c.clip_start, c.clip_end = 0.1, 12000
        self.camera = bpy.data.objects.new("Camera", c)
        self.camera.rotation_mode = "QUATERNION"
        s.collection.objects.link(self.camera)
        s.camera = self.camera

    def light(self):
        sun = bpy.data.lights.new("Sun", "SUN")
        sun.angle, sun.color = radians(1.0), (1.0, 0.90, 0.76)
        sun.shadow_maximum_resolution = 0.01
        self.sun = bpy.data.objects.new("Sun", sun)
        self.sun.rotation_euler = (radians(56), 0, radians(-52))
        self.scene.collection.objects.link(self.sun)
        world = self.scene.world = bpy.data.worlds.new("Sky")
        world.use_nodes = True
        t = world.node_tree
        t.nodes.clear()
        out, back, mix, ramp, place, split = (t.nodes.new("ShaderNode" + k) for k in ("OutputWorld", "Background", "Mix", "ValToRGB", "TexCoord", "SeparateXYZ"))
        ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[0].color = 0.0, (0.72, 0.80, 0.86, 1)
        ramp.color_ramp.elements[1].position, ramp.color_ramp.elements[1].color = 0.75, (0.16, 0.27, 0.48, 1)
        middle = ramp.color_ramp.elements.new(0.16)
        middle.color = (0.44, 0.57, 0.74, 1)
        mix.data_type = "RGBA"
        a, b = [s for s in mix.inputs if s.type == "RGBA"]
        t.links.new(place.outputs["Generated"], split.inputs[0])
        t.links.new(split.outputs[2], ramp.inputs[0])
        t.links.new(ramp.outputs[0], a)
        b.default_value = (*FOG, 1)
        t.links.new(next(s for s in mix.outputs if s.type == "RGBA"), back.inputs["Color"])
        t.links.new(back.outputs[0], out.inputs[0])
        self.sky, self.back = mix, back

    def weather(self, sight):
        dense = (3 / sight - 3 / 1000) / FOG_THINNER + CLEAR      # three times the sight range hides 95 %
        self.fog.nodes["Dense"].outputs[0].default_value = -dense
        thick = 1 - np.exp(-(dense - CLEAR) * 60)
        self.sky.inputs["Factor"].default_value = float(1 - np.exp(-(dense - CLEAR) * 900))
        self.sun.data.energy = 4.6 * (1 - 0.88 * thick)
        self.back.inputs["Strength"].default_value = 1.0
        return dense

    def pose(self, frame):
        f, row = self.log.frames, int(self.rows[frame])
        t = float(f["t"][row])
        eye, aim, lens = (x[frame] for x in self.camera_path)
        self.camera.location = Vector(eye.tolist())
        self.camera.rotation_quaternion = (Vector(aim.tolist()) - Vector(eye.tolist())).to_track_quat("-Z", "Y")
        self.camera.data.lens = float(lens)
        self.drone.pose(f, row, f["motor"])
        self.dense = self.weather(float(f["visibility"][row]))
        for b in self.balloons:
            b.pose(t)
        if self.streaks:
            self.streaks.pose(f, row, eye)
        if self.shot.route:
            self.route.data.bevel_depth = 0.0016 * float(np.linalg.norm(eye - np.array(aim)))
        if self.trail:
            self.trail.data.bevel_factor_end = max(0.001, min(1.0, (row / 10 - 0.8) / self.trail_rows))
        bpy.context.view_layer.update()
        return row, t

    def report(self, frame):
        row, t = self.pose(frame)
        d = self.drone
        return {"frame": frame, "row": row, "t": t, "matrix": [list(r) for r in d.root.matrix_world], "blades": [not d.blades[i].hide_render for i in sorted(d.blades)],
                "marks": [not d.marks[i].hide_render for i in sorted(d.marks)], "chute": not d.chute.children[0].hide_render, "eye": list(self.camera.matrix_world.translation),
                "balloon": [not b.body.hide_render for b in self.balloons], "fog": self.dense,
                "axles": [list(d.axles[i].matrix_world.translation) for i in sorted(d.axles)]}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("shot")
    p.add_argument("--frames", default="0:", help="first:last:step, or 3,14,15")
    p.add_argument("--out")
    p.add_argument("--report")
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--samples", type=int, default=16)
    a = p.parse_args(sys.argv[sys.argv.index("--") + 1:])
    shot = next(s for s in board.SHOTS if s.name == a.shot)
    stage = Stage(shot, a.width, a.samples)
    wanted = [int(x) for x in a.frames.split(",")] if ":" not in a.frames else range(shot.frames)[slice(*(int(x) if x else None for x in a.frames.split(":")))]
    if a.report:
        boxes = bpy.data.objects["Buildings"].data
        city = np.empty(len(boxes.vertices) * 3, "f4")
        boxes.vertices.foreach_get("co", city)
        Path(a.report).write_text(json.dumps({"frames": [stage.report(k) for k in wanted], "highest": float(city[2::3].max()), "corners": len(boxes.vertices)}))
        return
    for k in wanted:
        target = Path(a.out) / f"{k:05d}.png"
        stage.pose(k)
        stage.scene.render.filepath = str(target)
        bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    main()
