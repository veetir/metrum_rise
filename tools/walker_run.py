#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
The walkers' running clip, made from their baked walk (docs/vehicles.md "On foot").

  blender -b --factory-startup -P tools/walker_run.py -- <VAT folder> [preview folder]

The city's walkers ship as a rest mesh and a texture of offsets per vertex and frame
(`bake_vat_blend.py`), without their skeleton. This finds the skeleton again: vertices that move as
one rigid body in the walk are a bone, two bones' common still point is their joint, and each
vertex's weights are those that repeat the walk best. On it a run is posed: feet placed by the
ground's own speed while they stand, legs bent to reach them, arms bent and swung against the legs.
It writes `<who>_vat_run.exr` beside the walk, in the walk's layout and in its phase.
"""
import json
import math
import sys

import bpy
import numpy as np

BONES = ["pelvis", "chest", "head", "uarmL", "farmL", "uarmR", "farmR",
         "thighL", "shinL", "footL", "thighR", "shinR", "footR"]
PARENT = {"chest": "pelvis", "head": "chest", "uarmL": "chest", "farmL": "uarmL", "uarmR": "chest",
          "farmR": "uarmR", "thighL": "pelvis", "shinL": "thighL", "footL": "shinL",
          "thighR": "pelvis", "shinR": "thighR", "footR": "shinR"}
FRAMES = 30
# The ground one cycle covers, metres (walker_body.gd RUN_STRIDE_M), and the share of it a foot stands.
STRIDE_M = 3.1
STANCE = 0.23


def read(folder, who):
    gltf = json.load(open(f"{folder}/{who}_walk_rest.gltf"))
    blob = open(f"{folder}/{who}_walk_rest.bin", "rb").read()
    primitive = gltf["meshes"][0]["primitives"][0]

    def accessor(i):
        a = gltf["accessors"][i]
        view = gltf["bufferViews"][a["bufferView"]]
        width = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}[a["type"]]
        kind = {5126: "f4", 5123: "u2", 5125: "u4"}[a["componentType"]]
        start = view.get("byteOffset", 0) + a.get("byteOffset", 0)
        return np.frombuffer(blob, kind, a["count"] * width, start).reshape(-1, width)

    image = bpy.data.images.load(f"{folder}/{who}_vat_walk.exr")
    image.colorspace_settings.name = "Non-Color"
    wide, high = image.size
    walk = np.array(image.pixels[:], "f8").reshape(high, wide, 4)[::-1, :, :3]
    at = accessor(primitive["attributes"]["POSITION"]).astype(float)
    vertex = np.round(accessor(primitive["attributes"]["TEXCOORD_1"])[:, 0] * wide - 0.5).astype(int)
    rest = np.zeros((wide, 3))
    rest[vertex] = at
    return rest, walk, vertex[accessor(primitive["indices"]).ravel()].reshape(-1, 3)


def rigid(a, b, weight):
    """The turn and move that bring points `a` nearest to `b`."""
    weight = weight / weight.sum()
    ca, cb = weight @ a, weight @ b
    u, _, vt = np.linalg.svd(((a - ca) * weight[:, None]).T @ (b - cb))
    turn = vt.T @ np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    return turn, cb - turn @ ca


def first_guess(rest):
    names = []
    for x, y, _ in rest:
        side, out = ("L" if x > 0 else "R"), abs(x)
        if y > 1.48:
            names.append("head")
        elif y > 0.62 and out > (0.19 if y > 1.15 else 0.2):
            names.append(("uarm" if y > 1.12 else "farm") + side)
        elif y > 0.85:
            names.append("chest" if y > 1.08 else "pelvis")
        else:
            names.append(("thigh" if y > 0.48 else "shin" if y > 0.11 else "foot") + side)
    return np.array([BONES.index(n) for n in names])


def skeleton(rest, walk):
    """Bones' motions in the walk, each vertex's bone and weights, and the joints."""
    posed = rest[None] + walk
    label = first_guess(rest)
    for _ in range(40):
        motion = [[rigid(rest, frame, (label == k) + 1e-9) for frame in posed] for k in range(len(BONES))]
        moved = np.stack([[rest @ turn.T + move for turn, move in bone] for bone in motion])
        error = ((moved - posed[None]) ** 2).sum(3).mean(1)
        new = error.argmin(0)
        if (new == label).all():
            break
        label = new
    # Each vertex by its bone, that bone's neighbours and, round the hips, both thighs.
    weights = np.zeros((len(rest), len(BONES)))
    for v in range(len(rest)):
        name = BONES[label[v]]
        near = {name, PARENT.get(name, name)} | {c for c, p in PARENT.items() if p == name}
        if name in ("pelvis", "thighL", "thighR") or (name == "chest" and rest[v, 1] < 1.0):
            near |= {"pelvis", "thighL", "thighR"}
        ids = [BONES.index(n) for n in near]
        # Least squares over weights that are positive and sum to one, by dropping negatives.
        while True:
            a = np.concatenate([moved[ids, :, v].reshape(len(ids), -1).T, 100.0 * np.ones((1, len(ids))),
                                0.02 * np.eye(len(ids))])
            b = np.concatenate([posed[:, v].ravel(), [100.0], 0.02 * np.array([i == label[v] for i in ids], float)])
            w = np.linalg.lstsq(a, b, rcond=None)[0]
            if (w >= -1e-6).all() or len(ids) == 1:
                break
            ids.pop(int(w.argmin()))
        weights[v, ids] = np.clip(w, 0, None) / np.clip(w, 0, None).sum()
    joints = {}
    for child, parent in PARENT.items():
        c, p = BONES.index(child), BONES.index(parent)
        a = np.concatenate([motion[c][f][0] - motion[p][f][0] for f in range(len(posed))])
        b = np.concatenate([motion[p][f][1] - motion[c][f][1] for f in range(len(posed))])
        # A hinge says nothing along its axis: there, the middle of where the two bones meet.
        gap = np.linalg.norm(rest[label == c][:, None] - rest[label == p][None], axis=2)
        meet = np.concatenate([rest[label == c][gap.min(1) < 0.09], rest[label == p][gap.min(0) < 0.09]])
        middle = (meet.min(0) + meet.max(0)) / 2 if len(meet) else (rest[label == c].mean(0) + rest[label == p].mean(0)) / 2
        pull = 0.25 * math.sqrt(len(posed)) * 0.3
        joints[child] = np.linalg.solve(a.T @ a + pull * np.eye(3), a.T @ b + pull * middle)
    skinned = np.einsum("vk,kfvc->fvc", weights, moved)
    print("RUN fit: %.1f mm off the walk, worst %.0f" % (1000 * math.sqrt(((skinned - posed) ** 2).sum(2).mean()),
                                                        1000 * math.sqrt(((skinned - posed) ** 2).sum(2).max())))
    return motion, label, weights, joints


def turn_x(a):
    """Swings what hangs down forwards (+Z) by `a`."""
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, s], [0, -s, c]], float)


def turn_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def turn_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def angle(way):
    """How far forwards of straight down `way` points, side on."""
    return math.atan2(way[2], -way[1])


def smooth(keys, s):
    """A closed curve through (s, value...) keys."""
    keys = np.array(keys, float)
    n = len(keys)
    i = int(np.searchsorted(keys[:, 0], s % 1.0, "right")) - 1
    t = [keys[(i + d) % n, 0] + (i + d) // n for d in (-1, 0, 1, 2)]
    v = [keys[(i + d) % n, 1:] for d in (-1, 0, 1, 2)]
    span = t[2] - t[1]
    m1 = (v[2] - v[0]) / (t[2] - t[0]) * span
    m2 = (v[3] - v[1]) / (t[3] - t[1]) * span
    u = (s % 1.0 - t[1] + (1.0 if s % 1.0 < t[1] else 0.0)) / span
    return ((2 * u**3 - 3 * u**2 + 1) * v[1] + (u**3 - 2 * u**2 + u) * m1
            + (3 * u**2 - 2 * u**3) * v[2] + (u**3 - u**2) * m2)


def run(rest, walk):
    motion, label, weights, joint = skeleton(rest, walk)
    for name in joint:
        print("RUN joint %-6s %s" % (name, np.round(joint[name], 3)))
    frames = len(walk)

    def points(name):
        return rest[label == BONES.index(name)]

    # A foot's own flat pose: the frame of the walk in which it is lowest and stands.
    flat, sole = {}, {}
    for side in "LR":
        k = BONES.index("foot" + side)
        own = points("foot" + side)
        spread = [np.ptp((own @ motion[k][f][0].T + motion[k][f][1])[:, 1]) for f in range(frames)]
        f = int(np.argmin(spread))
        flat[side] = motion[k][f][0]
        placed = (own - joint["foot" + side]) @ flat[side].T
        sole[side] = {"drop": -placed[:, 1].min(), "toe": placed[:, 2].max(), "heel": placed[:, 2].min()}
    # The body's middle pose over the walk, and when the walk's right foot lands.
    level = {}
    for name in ("pelvis", "chest", "head"):
        u, _, vt = np.linalg.svd(sum(turn for turn, _ in motion[BONES.index(name)]))
        level[name] = u @ vt
    foot = BONES.index("footR")
    ahead = [(joint["footR"] @ motion[foot][f][0].T + motion[foot][f][1])[2] for f in range(frames)]
    lands = int(np.argmax(ahead)) / (frames - 1)
    hip = joint["thighR"][1] / 2 + joint["thighL"][1] / 2
    size = {side: (np.linalg.norm((joint["shin" + side] - joint["thigh" + side])[1:]),
                   np.linalg.norm((joint["foot" + side] - joint["shin" + side])[1:])) for side in "LR"}
    drop = (sole["L"]["drop"] + sole["R"]["drop"]) / 2
    reach = sum(size["R"] + size["L"]) / 2
    print("RUN lands at %.2f, hips %.2f m, leg %.2f m, ankle %.3f m, foot %.2f to %.2f" % (
        lands, hip, reach, drop, sole["R"]["heel"], sole["R"]["toe"]))
    wrist = {side: points("farm" + side)[points("farm" + side)[:, 1].argsort()[:12]].mean(0) for side in "LR"}

    def ankle(side, s):
        """Where the ankle is, ahead of the hips and over the ground, and the foot's pitch, toes up."""
        travel = STRIDE_M * STANCE
        ball = 0.94 * sole[side]["toe"]
        first = 0.47 * travel  # where the foot's front lands

        def standing(share):
            pitch = 0.10 * (1 - min(share / 0.18, 1)) - 1.05 * max((share - 0.42) / 0.58, 0) ** 1.6
            z = first - travel * share
            # Pivots on its front once the heel lifts.
            up = turn_x(pitch) @ np.array([0, sole[side]["drop"], -ball])
            return np.array([z + up[2], up[1], pitch])

        if s < STANCE:
            return standing(s / STANCE)
        a, b = standing(1.0), standing(0.0)
        slope = (standing(1.0) - standing(0.98)) / 0.02 / STANCE
        away = (standing(0.02) - standing(0.0)) / 0.02 / STANCE
        keys = [(STANCE, a), (0.40, [-0.60 * reach, 0.56 * reach, -1.55]), (0.54, [-0.28 * reach, 0.66 * reach, -1.25]),
                (0.70, [0.20 * reach, 0.52 * reach, -0.45]), (0.86, [0.50 * reach, 0.36 * reach, 0.05]), (1.0, b)]
        for i in range(5):
            (t1, v1), (t2, v2) = keys[i], keys[i + 1]
            if s <= t2:
                h, u = t2 - t1, (s - t1) / (t2 - t1)

                def tangent(j):
                    if j == 0:
                        return slope * 0.6
                    if j == 5:
                        return away * 0.6
                    return (np.array(keys[j + 1][1]) - np.array(keys[j - 1][1])) / (keys[j + 1][0] - keys[j - 1][0])

                v1, v2 = np.array(v1), np.array(v2)
                return ((2 * u**3 - 3 * u**2 + 1) * v1 + (u**3 - 2 * u**2 + u) * h * tangent(i)
                        + (3 * u**2 - 2 * u**3) * v2 + (u**3 - u**2) * h * tangent(i + 1))

    # The hips, highest in the middle of the flight, lowest under the stance.
    flight = (STANCE + 0.5) / 2

    def hips(s):
        return 0.945 * reach + drop + 0.035 * math.cos(4 * math.pi * (s - flight))

    clip, short = np.zeros_like(walk), 0.0
    for f in range(frames):
        # The right foot's own time. The game plays the walk's rows last to first (agents.gd).
        s = lands - f / (frames - 1)
        swing = math.cos(2 * math.pi * (s + 0.02))  # 1 with the right leg ahead
        arms = math.cos(2 * math.pi * (s + 0.10))
        turn, at = {}, {}
        turn["pelvis"] = turn_y(0.10 * swing) @ turn_x(-0.10) @ level["pelvis"]
        turn["chest"] = turn_y(-0.16 * swing) @ turn_x(-0.20) @ level["chest"]
        turn["head"] = turn_x(-0.05) @ level["head"]
        middle = (joint["thighL"] + joint["thighR"]) / 2
        origin = np.array([0.0, hips(s), 0.0])
        at["pelvis"] = lambda p: origin + turn["pelvis"] @ (p - middle)

        def hang(name, parent):
            """`name` turned as said about its joint, which its parent carries."""
            here = at[parent](joint[name])
            at[name] = lambda p, t=turn[name], j=joint[name], h=here: h + t @ (p - j)
            return here

        hang("chest", "pelvis")
        hang("head", "chest")
        for side, own in (("R", s % 1.0), ("L", (s + 0.5) % 1.0)):
            z, y, pitch = ankle(side, own)
            here = at["pelvis"](joint["thigh" + side])
            way = np.array([0.0, y - here[1], z])
            upper, lower = size[side]
            far = np.linalg.norm(way)
            short = max(short, far - (upper + lower) * 0.998)
            far = min(far, (upper + lower) * 0.998)
            bend = math.acos(np.clip((upper**2 + far**2 - lower**2) / (2 * upper * far), -1, 1))
            thigh = angle(way) + bend
            knee = np.array([0, here[1] - upper * math.cos(thigh), here[2] + upper * math.sin(thigh)])
            shin = angle(np.array([0, y, z]) - knee)
            turn["thigh" + side] = turn_x(thigh - angle(joint["shin" + side] - joint["thigh" + side]))
            hang("thigh" + side, "pelvis")
            turn["shin" + side] = turn_x(shin - angle(joint["foot" + side] - joint["shin" + side]))
            hang("shin" + side, "thigh" + side)
            turn["foot" + side] = turn_x(pitch) @ flat[side]
            hang("foot" + side, "shin" + side)
        for side, sign in (("R", -1.0), ("L", 1.0)):
            # The arm goes with the other leg.
            fore = sign * arms
            upper = -0.32 + 0.72 * fore
            lower = upper + 1.62 + 0.22 * fore
            inward = turn_y(-sign * 0.35)
            outward = turn_z(sign * 0.10)
            turn["uarm" + side] = outward @ turn_x(upper - angle(joint["farm" + side] - joint["uarm" + side]))
            hang("uarm" + side, "chest")
            turn["farm" + side] = outward @ inward @ turn_x(lower - angle(wrist[side] - joint["farm" + side]))
            hang("farm" + side, "uarm" + side)
        posed = np.zeros_like(rest)
        for k, name in enumerate(BONES):
            zero = at[name](np.zeros(3))
            posed += weights[:, k:k + 1] * (rest @ turn[name].T + zero)
        clip[f] = posed - rest
    print("RUN legs fall short of the pose by %.0f mm at most, lowest point %.0f mm" % (
        1000 * short, 1000 * (clip + rest)[..., 1].min()))
    return clip


def write(path, clip):
    high, wide, _ = clip.shape
    image = bpy.data.images.new("run", wide, high, float_buffer=True, is_data=True)
    image.colorspace_settings.name = "Non-Color"
    pixels = np.ones((high, wide, 4), "f4")
    pixels[..., :3] = clip[::-1]
    image.pixels = pixels.ravel()
    image.filepath_raw = path
    image.file_format = "OPEN_EXR"
    image.save()


def preview(path, rest, clip, faces):
    """Every third frame side on and from the front, painted far to near."""
    cell, scale = 260, 125.0
    shown = range(0, len(clip) - 1, 3)
    sheet = np.ones((2 * cell, cell * len(shown), 3), "f4") * 0.93
    for column, f in enumerate(shown):
        points = rest + clip[f]
        for row, (across, depth) in enumerate(((points[:, 2], points[:, 0]), (points[:, 0], points[:, 2]))):
            flat = np.stack([across * scale + cell / 2, points[:, 1] * scale + 12, depth * scale], 1)
            nearest = np.full((cell, cell), -1e9)
            for tri in faces:
                p = flat[tri]
                normal = np.cross(points[tri[1]] - points[tri[0]], points[tri[2]] - points[tri[0]])
                size = np.linalg.norm(normal)
                if size < 1e-12:
                    continue
                shade = 0.25 + 0.6 * abs(normal / size @ np.array([0.5, 0.6, 0.62]))
                lo, hi = np.floor(p[:, :2].min(0)).astype(int), np.ceil(p[:, :2].max(0)).astype(int)
                lo, hi = np.maximum(lo, 0), np.minimum(hi, cell - 1)
                if (hi < lo).any():
                    continue
                x, y = np.meshgrid(np.arange(lo[0], hi[0] + 1), np.arange(lo[1], hi[1] + 1))
                area = (p[1, 0] - p[0, 0]) * (p[2, 1] - p[0, 1]) - (p[2, 0] - p[0, 0]) * (p[1, 1] - p[0, 1])
                if abs(area) < 1e-9:
                    continue
                b = ((x - p[0, 0]) * (p[2, 1] - p[0, 1]) - (p[2, 0] - p[0, 0]) * (y - p[0, 1])) / area
                c = ((p[1, 0] - p[0, 0]) * (y - p[0, 1]) - (x - p[0, 0]) * (p[1, 1] - p[0, 1])) / area
                z = p[0, 2] + b * (p[1, 2] - p[0, 2]) + c * (p[2, 2] - p[0, 2])
                seen = (b >= 0) & (c >= 0) & (b + c <= 1) & (z > nearest[y, x])
                nearest[y[seen], x[seen]] = z[seen]
                left = points[tri, 0].mean() > 0
                colour = np.array([0.55, 0.75, 1.0] if left else [1.0, 0.72, 0.55]) * shade
                sheet[y[seen] + (1 - row) * cell, x[seen] + column * cell] = colour
            sheet[(1 - row) * cell + 12, column * cell:(column + 1) * cell] = 0.4
    image = bpy.data.images.new("sheet", sheet.shape[1], sheet.shape[0])
    pixels = np.ones((*sheet.shape[:2], 4), "f4")
    pixels[..., :3] = sheet
    image.pixels = pixels.ravel()
    image.filepath_raw = path
    image.file_format = "PNG"
    image.save()


if __name__ == "__main__":
    told = sys.argv[sys.argv.index("--") + 1:]
    for who in ("male", "female"):
        rest, walk, faces = read(told[0], who)
        clip = run(rest, walk)
        if len(told) > 1:
            preview(f"{told[1]}/{who}_walk.png", rest, walk, faces)
            preview(f"{told[1]}/{who}_run.png", rest, clip, faces)
        write(f"{told[0]}/{who}_vat_run.exr", clip)
