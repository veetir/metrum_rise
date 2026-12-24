# SPDX-License-Identifier: GPL-3.0-or-later
"""Builds the helipad's models in Blender, from nothing but this file:

    blender -b --factory-startup -P tools/helipad_models.py -- OUT_FOLDER [STILL.png]

`helipad_deck.glb` is a round deck with its marking cut into the top and its edge lights: it lies on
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

COLOURS = {
    # name: (colour, roughness, metallic, glow)
    "deck": ((0.17, 0.18, 0.18), 0.9, 0.0, 0.0),
    "paint": ((0.92, 0.92, 0.90), 0.75, 0.0, 0.0),
    "housing": ((0.75, 0.52, 0.05), 0.6, 0.0, 0.0),
    "lens": ((0.02, 0.85, 0.28), 0.3, 0.0, 1.0),
    "steel": ((0.62, 0.63, 0.62), 0.5, 0.15, 0.0),
    "sock_orange": ((0.90, 0.24, 0.03), 0.85, 0.0, 0.0),
    "sock_white": ((0.90, 0.90, 0.88), 0.85, 0.0, 0.0),
    "beacon": ((0.95, 0.05, 0.02), 0.3, 0.0, 1.0),
}


def grain():
    """A tile of brushed concrete, 4 m across: near white, tinted by each material."""
    rng = np.random.default_rng(7)
    n = 256
    freq = np.fft.fftfreq(n)
    radius = np.hypot(freq[:, None], freq[None, :])
    radius[0, 0] = 1.0
    out = np.zeros((n, n))
    for power, weight in ((1.7, 0.7), (0.5, 0.3)):
        spectrum = np.fft.fft2(rng.standard_normal((n, n))) / radius ** power
        spectrum[0, 0] = 0.0
        field = np.fft.ifft2(spectrum).real
        out += weight * field / field.std()
    value = np.clip(0.90 + 0.035 * out, 0.0, 1.0)
    image = bpy.data.images.new("concrete", n, n)
    pixels = np.ones((n, n, 4))
    pixels[..., :3] = value[..., None]
    image.pixels = pixels.ravel().tolist()
    image.pack()
    return image


def material(name, image):
    colour, rough, metal, glow = COLOURS[name]
    made = bpy.data.materials.new(name)
    made.use_nodes = True
    made.use_backface_culling = not name.startswith("sock")
    tree = made.node_tree
    shader = tree.nodes["Principled BSDF"]
    shader.inputs["Roughness"].default_value = rough
    shader.inputs["Metallic"].default_value = metal
    shader.inputs["Base Color"].default_value = (*colour, 1.0)
    if name in ("deck", "paint"):
        texture = tree.nodes.new("ShaderNodeTexImage")
        texture.image = image
        mix = tree.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        mix.blend_type = "MULTIPLY"
        mix.inputs["Factor"].default_value = 1.0
        mix.inputs[7].default_value = (*colour, 1.0)
        tree.links.new(texture.outputs["Color"], mix.inputs[6])
        tree.links.new(mix.outputs[2], shader.inputs["Base Color"])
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
                uv.data[loop].uv = (p.x / 4.0, p.y / 4.0) if flat else (math.atan2(p.y, p.x) * DECK_R / 4.0, p.z / 4.0)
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
    """The top is one sheet in two paints, so no paint can flicker against the deck."""
    b = Builder()
    sides = SIDES if detail == 0 else 40

    def ring(r, z=DECK_M):
        return [(r * math.cos(math.tau * k / sides), r * math.sin(math.tau * k / sides), z) for k in range(sides)]

    bevel = 0.03
    loops = [ring(RING[0]), ring(RING[1]), ring(DECK_R - bevel), ring(DECK_R, DECK_M - bevel), ring(DECK_R, 0.0)]
    for (low, high), kind in zip(zip(loops, loops[1:]), ("paint", "deck", "deck", "deck")):
        for k in range(sides):
            b.face([low[k], high[k], high[(k + 1) % sides], low[(k + 1) % sides]], kind)
    # The H and what is round it, as a grid; the rest of the disc fans out from the grid's border.
    xs = [-H_WIDE / 2, -H_WIDE / 2 + H_LINE, H_WIDE / 2 - H_LINE, H_WIDE / 2]
    ys = [-H_TALL / 2, -H_LINE / 2, H_LINE / 2, H_TALL / 2]
    for i in range(3):
        for j in range(3):
            kind = "paint" if i != 1 or j == 1 else "deck"
            b.face([(xs[i], ys[j], DECK_M), (xs[i + 1], ys[j], DECK_M), (xs[i + 1], ys[j + 1], DECK_M), (xs[i], ys[j + 1], DECK_M)], kind)
    border = [(x, ys[0]) for x in xs] + [(xs[3], y) for y in ys[1:]] + [(x, ys[3]) for x in xs[2::-1]] + [(xs[0], y) for y in ys[2:0:-1]]
    outer = [(p[0], p[1]) for p in loops[0]]
    i = j = 0
    at = lambda p: math.atan2(p[1], p[0]) % math.tau
    start = min(range(len(border)), key=lambda k: at(border[k]))
    border = border[start:] + border[:start]
    turn = lambda points, k: at(points[k % len(points)]) + math.tau * (k // len(points))
    while i < len(border) or j < len(outer):
        inner_next = i < len(border) and (j >= len(outer) or turn(border, i + 1) <= turn(outer, j + 1))
        a, c = border[i % len(border)], outer[j % len(outer)]
        d = border[(i + 1) % len(border)] if inner_next else outer[(j + 1) % len(outer)]
        b.face([(*a, DECK_M), (*c, DECK_M), (*d, DECK_M)], "deck")
        if inner_next:
            i += 1
        else:
            j += 1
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
    b.post(0, 0, 0.0, 0.12, 0.26, 0.26, "deck", sides)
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
    image = grain()
    materials = {name: material(name, image) for name in COLOURS}
    for name, build in (("helipad_deck", deck), ("helipad_windsock", windsock)):
        for detail in (0, 1):
            node = build(materials, detail)
            node.data.calc_loop_triangles()
            path = os.path.join(args[0], name + ("" if detail == 0 else "_far") + ".glb")
            bpy.ops.export_scene.gltf(filepath=path, export_format="GLB", use_selection=True, export_yup=True)
            print("HELIPAD %s: %d triangles" % (os.path.basename(path), len(node.data.loop_triangles)))
            clear()
    if len(args) > 1:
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
