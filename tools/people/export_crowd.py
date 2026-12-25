# SPDX-License-Identifier: GPL-3.0-or-later
"""Bakes the crowd's figures (crowd.py) in the layout the walkers' shader reads (docs/traffic.md
"Walker drawing"): a rest mesh standing, the walk as a texture of offsets, the palette, and
`<name>_shapes.exr`, the offsets of the three body shapes, a row each: heavy, old, muscular.

    blender -b --factory-startup -P tools/people/export_crowd.py -- godot/assets/models/people/crowd
"""
import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpy, json; import numpy as np; import crowd; from people import SI; from pose import poses, skin; from clips import gait
OUT = sys.argv[sys.argv.index("--")+1]; os.makedirs(OUT, exist_ok=True); FRAMES = 30
# sRGB: what the game does not recolour keeps these; the top, trousers and hair are each walker's own
PALETTE = dict(skin=(.86, .69, .60), top=(.36, .42, .52), layer=(.82, .82, .80), trousers=(.24, .28, .36), shoes=(.17, .16, .16), sole=(.72, .71, .68), hair=(.36, .27, .19), white=(.86, .85, .83), iris=(.34, .42, .48), pupil=(.06, .06, .06), band=(.8, .8, .8), trim=(.15, .15, .16))
def write(path, clip):
    """Offsets, a row a frame, the first on top."""
    high, wide, _ = clip.shape; image = bpy.data.images.new("clip", wide, high, float_buffer=True, is_data=True); image.colorspace_settings.name = "Non-Color"
    px = np.ones((high, wide, 4), "f4"); px[..., :3] = clip[::-1]; image.pixels = px.ravel(); image.filepath_raw = path; image.file_format = "OPEN_EXR"; image.save()
flip = lambda P: np.stack([P[:, 0], P[:, 2], -P[:, 1]], 1).astype("f4")
for who, outfit, hair, stride in crowd.WHO:
    name = f"{who}_{outfit}"; bpy.ops.wm.read_factory_settings(use_empty=True); b, P, F, S, C, W = crowd.figure(who, outfit, hair); z = b.size; R, mv = poses(b)["stand"]
    at = lambda Q, R, mv: skin(b, Q, W, R, mv)*z
    rest = at(P, R, mv); n = len(P); me = bpy.data.meshes.new(name); me.from_pydata([tuple(map(float, v)) for v in rest], [], F); me.polygons.foreach_set("use_smooth", [True]*len(F))
    u0, u1 = me.uv_layers.new(name="UVMap"), me.uv_layers.new(name="UVMap_VertexID"); c = me.color_attributes.new("tint", "FLOAT_COLOR", "POINT"); t = np.ones((n, 4)); t[:, :3] = np.clip(C, 0, 1); c.data.foreach_set("color", t.ravel()); me.color_attributes.active_color = c; me.color_attributes.render_color_index = 0
    for f, s in zip(me.polygons, S):
        for l, v in zip(f.loop_indices, f.vertices): u0.data[l].uv = ((s+.5)/16, .5); u1.data[l].uv = ((v+.5)/n, .5)
    me.materials.append(bpy.data.materials.new("cloth")); ob = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(ob); ob.select_set(True)
    bpy.ops.export_scene.gltf(filepath=f"{OUT}/{name}_walk_rest.gltf", export_format="GLTF_SEPARATE", export_yup=True, use_selection=True, export_animations=False, export_vertex_color="ACTIVE", export_all_vertex_colors=False)
    # the walk begins as the left foot lands, one row more than the cycle so that the last is the first again
    G = gait(b, "walk", stride/z, FRAMES-1); G.append(G[0]); write(f"{OUT}/{name}_vat_walk.exr", np.stack([flip(at(P, r, m)-rest) for r, m in G]))
    write(f"{OUT}/{name}_shapes.exr", np.stack([flip(at(P+d, R, mv)-rest) for d in (b.heavy(P), b.old(P), b.muscular(P))]))
    im = bpy.data.images.new("palette", 16, 1, alpha=True); px = np.ones((16, 4), "f4")
    for k, i in SI.items(): px[i, :3] = PALETTE[k]
    im.pixels = px.ravel(); im.filepath_raw = f"{OUT}/{name}_palette.png"; im.file_format = "PNG"; im.save()
    g = json.load(open(f"{OUT}/{name}_walk_rest.gltf")); print("CROWD", name, "points", n, "drawn points", g["accessors"][0]["count"], "triangles", len(F), "tall", rest[:, 2].max().round(3), "lowest", rest[:, 2].min().round(3), list(g["meshes"][0]["primitives"][0]["attributes"]))
