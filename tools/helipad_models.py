# SPDX-License-Identifier: GPL-3.0-or-later
"""Builds the helipad's models in Blender, from nothing but this file:

    blender -b --factory-startup -P tools/helipad_models.py -- OUT_FOLDER [STILL.png]

`helipad_deck.glb` is a round deck, its worn asphalt and marking one picture, with its edge lights: it lies on
the ground or on a roof alike. `helipad_windsock.glb` stands beside it. Blender's +Z is up.
"""
import math
import os
import sys

import bpy
import numpy as np

DECK_R = 9.0
DECK_M = 0.10
RING = (7.6, 8.0)  # The white line round the landing area.
H_TALL, H_WIDE, H_LINE = 4.0, 2.6, 0.55
LIGHTS = 16
LIGHT_R = 8.55
SIDES = 96
SHEET_M = 18.4  # The picture of the deck covers this square.
SHEET_PX = (2048, 512)  # Near and far.

COLOURS = {
    # name: (colour, roughness, metallic, glow)
    "deck": ((0.12, 0.12, 0.115), 0.9, 0.0, 0.0),
    "foot": ((0.30, 0.30, 0.29), 0.9, 0.0, 0.0),
    "housing": ((0.75, 0.52, 0.05), 0.6, 0.0, 0.0),
    "lens": ((0.02, 0.85, 0.28), 0.3, 0.0, 1.0),
    "steel": ((0.62, 0.63, 0.62), 0.5, 0.15, 0.0),
    "sock_orange": ((0.90, 0.24, 0.03), 0.85, 0.0, 0.0),
    "sock_white": ((0.90, 0.90, 0.88), 0.85, 0.0, 0.0),
    "beacon": ((0.95, 0.05, 0.02), 0.3, 0.0, 1.0),
}


def surface(n):
    """The whole deck from above, SHEET_M across and `n` pixels a side: worn asphalt with its paving
    joints, sealed cracks, oil and the scuffs of skids, under paint that has started to flake.
    Returns its colour and its roughness."""
    rng = np.random.default_rng(11)
    line = (np.arange(n) + 0.5) / n * SHEET_M - SHEET_M / 2
    x, y = np.meshgrid(line, line)
    freq = np.fft.fftfreq(n, SHEET_M / n)
    radius = np.hypot(freq[:, None], freq[None, :])

    def cloud(low, high, power=1.0):
        """Noise with features between `low` and `high` metres, mean 0 and deviation 1."""
        wide = np.where((radius > 1 / high) & (radius < 1 / low), np.maximum(radius, 1e-6) ** -power, 0.0)
        field = np.fft.ifft2(np.fft.fft2(rng.standard_normal((n, n))) * wide).real
        return field / field.std()

    step = lambda low, high, v: np.clip((v - low) / (high - low), 0, 1) ** 2 * (3 - 2 * np.clip((v - low) / (high - low), 0, 1))
    pixel = SHEET_M / n
    stones = cloud(max(0.016, 2 * pixel), 0.06, 0.3)
    patches = cloud(0.8, 9.0, 1.4)
    blotches = cloud(0.12, 0.9, 1.0)
    away = np.hypot(x, y)
    value = 0.115 * (1 + 0.16 * stones + 0.11 * patches + 0.05 * blotches)
    value += 0.05 * step(1.5, 2.6, stones)  # The pale stones that lie bare.
    rough = 0.90 + 0.03 * stones
    # Laid in three strips, each a shade of its own.
    strip = np.floor((x + 1.9 + 0.012 * cloud(0.3, 3.0)) / 3.8)
    value *= 1 + 0.07 * np.sin(strip * 2.4 + 0.6)
    joint = np.abs((x + 1.9 + 0.012 * cloud(0.3, 3.0)) % 3.8 - 1.9)
    value *= 1 - 0.45 * step(1.885, 1.897, joint)
    # Cracks: where a slow noise crosses zero, in some places only, and tar poured over most.
    bend = cloud(1.0, 14.0, 2.2)
    slope = np.hypot(*np.gradient(bend, pixel)) + 0.4
    crack = np.abs(bend) / slope
    where = step(1.15, 1.5, cloud(3.0, 12.0, 1.2))
    tar = (1 - step(0.022, 0.034, crack + 0.006 * blotches)) * where
    # Oil and soot under where the engines stand, and scuffs from the skids, 2.2 m apart.
    oil = step(1.3, 3.2, cloud(0.2, 1.6, 1.6) + 1.7 * np.exp(-(away / 2.0) ** 2))
    scuff = np.zeros((n, n))
    for turn, cx, cy, long in ((0.05, 0.1, -0.2, 1.5), (-0.13, -0.25, 0.35, 1.3), (0.32, 0.3, 0.15, 1.1), (3.0, 0.0, -0.6, 1.4), (1.45, -0.4, 0.1, 1.0)):
        u, v = (x - cx) * math.cos(turn) + (y - cy) * math.sin(turn), -(x - cx) * math.sin(turn) + (y - cy) * math.cos(turn)
        for side in (-1.1, 1.1):
            scuff = np.maximum(scuff, np.exp(-((u - side) / 0.045) ** 2) * (1 - step(long * 0.6, long, np.abs(v))))
    scuff *= step(-0.9, 0.8, cloud(0.04, 0.5, 0.6))
    # Dust and a little moss blown against the rim.
    rim = step(DECK_R - 1.3, DECK_R, away + 0.35 * patches * 0.5)
    colour = value[..., None] * np.array([1.0, 0.985, 0.955])
    # The paint, flaked where the stones stand out and scrubbed thin in the middle.
    ring = (away > RING[0]) & (away < RING[1])
    letter = (np.abs(y) < H_TALL / 2) & (np.abs(x) < H_WIDE / 2) & ((np.abs(x) > H_WIDE / 2 - H_LINE) | (np.abs(y) < H_LINE / 2))
    painted = np.where(ring | letter, 1.0, 0.0)
    wear = 0.9 * stones + 0.8 * blotches + 0.55 * patches + 0.7 * np.exp(-(away / 2.6) ** 2)
    painted *= 1 - 0.88 * step(1.25, 2.2, wear)
    white = (0.60 + 0.03 * stones + 0.035 * blotches)[..., None] * np.array([1.0, 0.985, 0.93])
    colour = colour * (1 - painted[..., None]) + white * painted[..., None]
    rough = rough * (1 - painted) + 0.70 * painted
    for mask, tint, much, shine in ((rim * step(-0.5, 1.4, blotches), (0.115, 0.112, 0.07), 0.55, 0.95), (oil, (0.040, 0.039, 0.037), 0.6, 0.62),
                                    (scuff, (0.022, 0.022, 0.023), 0.75, 0.75), (tar, (0.018, 0.018, 0.019), 0.75, 0.55)):
        share = (much * mask)[..., None]
        colour = colour * (1 - share) + np.array(tint) * share
        rough = rough * (1 - share[..., 0]) + shine * share[..., 0]
    return np.clip(colour, 0.0, 1.0), np.clip(rough, 0.0, 1.0)


def picture(name, pixels, colour):
    n = len(pixels)
    image = bpy.data.images.new(name, n, n)
    if not colour:
        image.colorspace_settings.name = "Non-Color"
    out = np.ones((n, n, 4), np.float32)
    if colour:
        pixels = np.where(pixels <= 0.0031308, pixels * 12.92, 1.055 * pixels ** (1 / 2.4) - 0.055)
    out[..., :3] = pixels
    image.pixels.foreach_set(out.ravel())
    image.pack()
    return image


def material(name, maps):
    colour, rough, metal, glow = COLOURS[name]
    made = bpy.data.materials.new(name)
    made.use_nodes = True
    made.use_backface_culling = not name.startswith("sock")
    tree = made.node_tree
    shader = tree.nodes["Principled BSDF"]
    shader.inputs["Roughness"].default_value = rough
    shader.inputs["Metallic"].default_value = metal
    shader.inputs["Base Color"].default_value = (*colour, 1.0)
    if name == "deck":
        top = tree.nodes.new("ShaderNodeTexImage")
        top.image = maps[0]
        tree.links.new(top.outputs["Color"], shader.inputs["Base Color"])
        grain = tree.nodes.new("ShaderNodeTexImage")
        grain.image = maps[1]
        parts = tree.nodes.new("ShaderNodeSeparateColor")
        tree.links.new(grain.outputs["Color"], parts.inputs["Color"])
        tree.links.new(parts.outputs["Green"], shader.inputs["Roughness"])
        tree.links.new(parts.outputs["Blue"], shader.inputs["Metallic"])
    if glow > 0.0:
        # The game lights only what has an emission texture, by night (RENDER-11).
        lamp = tree.nodes.new("ShaderNodeTexImage")
        lamp.image = bpy.data.images.new(name + "_glow", 4, 4)
        lamp.image.pixels = [*colour, 1.0] * 16
        lamp.image.pack()
        tree.links.new(lamp.outputs["Color"], shader.inputs["Emission Color"])
        shader.inputs["Emission Strength"].default_value = glow
    return made


class Builder:
    def __init__(self):
        self.points, self.faces, self.kinds = [], [], []

    def face(self, points, kind):
        start = len(self.points)
        self.points += points
        self.faces.append(tuple(range(start, start + len(points))))
        self.kinds.append(kind)

    def tube(self, rings, kind, sides, cap=True):
        """Rings of (centre, radius, axis u, axis v), joined; each quad flat or smooth by object."""
        loops = [[tuple(c[i] + r * (math.cos(a) * u[i] + math.sin(a) * v[i]) for i in range(3))
                  for a in (math.tau * k / sides for k in range(sides))] for c, r, u, v in rings]
        for low, high in zip(loops, loops[1:]):
            for k in range(sides):
                self.face([low[k], low[(k + 1) % sides], high[(k + 1) % sides], high[k]], kind)
        if cap:
            self.face(loops[-1], kind)
            self.face(loops[0][::-1], kind)

    def post(self, x, y, low, high, r0, r1, kind, sides, cap=True):
        up = ((1, 0, 0), (0, 1, 0))
        self.tube([((x, y, low), r0, *up), ((x, y, high), r1, *up)], kind, sides, cap)

    def made(self, name, materials):
        mesh = bpy.data.meshes.new(name)
        mesh.from_pydata(self.points, [], self.faces)
        kinds = sorted(set(self.kinds))
        for kind in kinds:
            mesh.materials.append(materials[kind])
        uv = mesh.uv_layers.new(name="UVMap")
        for polygon, kind in zip(mesh.polygons, self.kinds):
            polygon.material_index = kinds.index(kind)
            flat = abs(polygon.normal.z) > 0.5
            for loop in polygon.loop_indices:
                p = mesh.vertices[mesh.loops[loop].vertex_index].co
                # An edge takes the asphalt just inside it.
                k = 1.0 if flat else 0.97 - p.z
                uv.data[loop].uv = (p.x * k / SHEET_M + 0.5, p.y * k / SHEET_M + 0.5)
        node = bpy.data.objects.new(name, mesh)
        bpy.context.scene.collection.objects.link(node)
        bpy.context.view_layer.objects.active = node
        node.select_set(True)
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.mesh.remove_doubles(threshold=0.0005)
        bpy.ops.object.mode_set(mode="OBJECT")
        bpy.ops.object.shade_smooth_by_angle(angle=math.radians(35.0))
        return node


def deck(materials, detail):
    """A flat round slab; its marking is in the picture, so it wears with the asphalt."""
    b = Builder()
    sides = SIDES if detail == 0 else 40

    def ring(r, z=DECK_M):
        return [(r * math.cos(math.tau * k / sides), r * math.sin(math.tau * k / sides), z) for k in range(sides)]

    bevel = 0.03
    loops = [ring(DECK_R - bevel), ring(DECK_R, DECK_M - bevel), ring(DECK_R, 0.0)]
    b.face(loops[0], "deck")
    for low, high in zip(loops, loops[1:]):
        for k in range(sides):
            b.face([low[k], high[k], high[(k + 1) % sides], low[(k + 1) % sides]], "deck")
    for k in range(LIGHTS):
        a = math.tau * (k + 0.5) / LIGHTS
        x, y = LIGHT_R * math.cos(a), LIGHT_R * math.sin(a)
        if detail == 0:
            b.post(x, y, DECK_M, DECK_M + 0.05, 0.13, 0.11, "housing", 14)
            b.post(x, y, DECK_M + 0.05, DECK_M + 0.10, 0.075, 0.055, "lens", 12)
        else:
            b.post(x, y, DECK_M, DECK_M + 0.10, 0.11, 0.07, "lens", 5)
    return b.made("deck", materials)


def windsock(materials, detail):
    b = Builder()
    sides = 14 if detail == 0 else 6
    b.post(0, 0, 0.0, 0.12, 0.26, 0.26, "foot", sides)
    b.post(0, 0, 0.12, 5.2, 0.055, 0.035, "steel", sides)
    b.post(0, 0, 5.2, 5.34, 0.06, 0.05, "beacon", sides)
    # A sock half filled: it leaves the mast level and droops towards its end.
    count = 5
    sock = 16 if detail == 0 else 8
    rings, x, z, tilt = [], 0.14, 4.85, 0.10
    for k in range(count * 2 + 1):
        r = 0.30 - 0.018 * k
        rings.append(((x, 0.0, z), r, (0, 1, 0), (math.sin(tilt), 0, math.cos(tilt))))
        x += 0.24 * math.cos(tilt)
        z -= 0.24 * math.sin(tilt)
        tilt += 0.045
    for k in range(count):
        b.tube(rings[2 * k:2 * k + 3], "sock_white" if k % 2 else "sock_orange", sock, False)
    if detail == 0:
        for low in (-0.27, 0.27):
            axes = ((0, 1, 0), (0, 0, 1))
            b.tube([((0.0, 0, 4.85 + low), 0.012, *axes), ((0.16, 0, 4.85 + low), 0.012, *axes)], "steel", 6)
    return b.made("windsock", materials)


def clear():
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete()


def main():
    args = sys.argv[sys.argv.index("--") + 1:]
    clear()
    sheets = []
    for n in SHEET_PX:
        colour, rough = surface(n)
        orm = np.stack([np.ones_like(rough), rough, np.zeros_like(rough)], -1)
        maps = (picture("deck_%d" % n, colour, True), picture("deck_orm_%d" % n, orm, False))
        sheets.append({name: material(name, maps) for name in COLOURS})
    materials = sheets[0]
    for name, build in (("helipad_deck", deck), ("helipad_windsock", windsock)):
        for detail in (0, 1):
            materials = sheets[detail]
            node = build(materials, detail)
            node.data.calc_loop_triangles()
            path = os.path.join(args[0], name + ("" if detail == 0 else "_far") + ".glb")
            bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=True, export_yup=True,
                                      export_image_format="JPEG", export_image_quality=88)
            print("HELIPAD %s: %d triangles" % (os.path.basename(path), len(node.data.loop_triangles)))
            clear()
    if len(args) > 1:
        materials = sheets[0]
        deck(materials, 0)
        windsock(materials, 0).location = (10.5, 10.5, 0)
        scene = bpy.context.scene
        world = bpy.data.worlds.new("w")
        scene.world = world
        world.use_nodes = True
        world.node_tree.nodes["Background"].inputs[0].default_value = (0.6, 0.7, 0.85, 1)
        sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
        sun.data.energy = 3.0
        sun.rotation_euler = (0.7, 0.3, 0.5)
        scene.collection.objects.link(sun)
        camera = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
        camera.location = (3, -17, 7.5)
        camera.rotation_euler = (math.radians(66), 0, math.radians(8))
        scene.collection.objects.link(camera)
        scene.camera = camera
        scene.render.resolution_x, scene.render.resolution_y = 1500, 900
        scene.render.filepath = args[1]
        bpy.ops.render.render(write_still=True)


main()
