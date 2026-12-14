# SPDX-License-Identifier: GPL-3.0-or-later

"""Build the Finnish forest floor, in metres with ground at Z=0 (glTF Y=0).

blender --background --factory-startup --python tools/model_understory.py -- <out_dir>
For a tiled study add --study-job job_mesic.json --anchor X Z (densest point in the game log).
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import random
import struct
import sys
import tempfile
import time

import bpy
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import model_landscape as land
import model_trees as trees
from model_trees import TAU, UP, SIZE
from prepare_tree_models import THRESHOLD, foliage_levels, read_png

FOOT = -.075
BUDGET = {'bilberry': (350, 600), 'moss': (100, 220),
          'rock_moss': (350, 750), 'fern': (140, 260),
          'litter': (100, 220), 'log': (250, 600), 'bedrock': (400, 900)}


def radial(a):
    return Vector((math.cos(a), math.sin(a), 0))


# Shoot colour, maximum spread, crown height, number of rooted sprays.
SHRUBS = {
    'lingonberry': ((.355, .456, .171), 1.36, .218, 13),
    'heather': ((.222, .301, .106), 1.02, .44, 18),
    'crowberry': ((.254, .336, .144), 1.52, .159, 14),
    'bogberry': ((.336, .481, .342), 1.39, .468, 14),
    'labrador': ((.377, .461, .203), 1.17, .624, 14),
    'gale': ((.334, .443, .195), 1.36, .76, 14),
    'willow': ((.386, .508, .315), 1.63, 1.12, 14),
}
BUDGET.update({form: (180, 400 if form in ('heather', 'labrador') else 320) for form in SHRUBS})


def leaf_maps(form, out):
    """Four shoot tiles or two tall frond tiles, rooted at V=0."""
    fern = form == 'fern'
    rng = random.Random(183 + fern)
    base = np.array((.345, .515, .237) if fern else (.266, .381, .223))
    stem = np.array((.393, .485, .208) if fern else (.36, .34, .12))
    if form in SHRUBS:
        base = np.array(SHRUBS[form][0])
        stem = np.array((.41, .284, .155))
    image = np.zeros((SIZE, SIZE, 4), np.float32)
    image[..., :3] = base
    normal = np.empty_like(image)
    normal[:] = (.5, .5, 1, 1)

    def blade(start, end, width, tint, twig=False):
        # Work in tile space so the long fern pinnae retain their aspect ratio.
        a = np.array(start)
        delta = np.array(end) - a
        axis = delta / np.linalg.norm(delta)
        cross = np.array((-axis[1], axis[0]))
        x0, y0 = np.floor((np.minimum(a, end) - width) * scale).astype(int).clip(0, scale)
        x1, y1 = np.ceil((np.maximum(a, end) + width) * scale).astype(int).clip(0, scale)
        y, x = np.mgrid[y0:y1, x0:x1]
        x = (x + .5) / scale[0] - a[0]
        y = (y + .5) / scale[1] - a[1]
        t = (x * axis[0] + y * axis[1]) / np.linalg.norm(delta)
        q = (x * cross[0] + y * cross[1]) / width
        u = np.clip(t, 0, 1)
        if twig:
            edge = 1 - .30 * u
        elif fern:
            edge = (1 - u**2) ** .65 * (.66 + .34 * np.cos(86*u - 4*np.abs(q)))
        else:
            edge = np.sin(math.pi*u)**.52 * (.98 + .02*np.sin(90*u)) * (.93 + .14*u)
        mask = (t >= 0) & (t <= 1) & (np.abs(q) <= edge)
        light = .92 + .16*u - .15*np.abs(q) + .16*np.exp(-30*np.abs(q))
        light += .055*np.cos(44*u - 5*np.abs(q)) + .065*q
        region = np.s_[oy+y0:oy+y1, ox+x0:ox+x1]
        image[region][mask, :3] = tint * light[mask, None]
        image[region][mask, 3] = 1
        curve = q[mask, None] * cross * .42
        normal[region][mask, :2] = .5 + curve*.5
        normal[region][mask, 2] = .5 + .5*np.sqrt(1 - (curve*curve).sum(axis=1))

    scale = np.array((512, 1024 if fern else 512))
    for tile in range(2 if fern else 4):
        ox, oy = tile % 2 * 512, tile // 2 * 512
        blade((.5, 0), (.5, .965), .012, stem, True)
        if fern:
            for j in range(24):
                t = j / 24
                for sign in (-1, 1):
                    y = .155 + .80*t + sign*.006 + rng.uniform(-.005, .005)
                    reach = (.28 + .24*math.sin(math.pi*t)) * (1-t**2)**.78
                    reach *= rng.uniform(.76, 1.08)
                    blade((.5, y), (.5 + sign*reach, y + rng.uniform(.060, .11)*(1-.55*t)),
                          .023*(1-.48*t), base*rng.uniform(.72, 1.18))
            blade((.5, .94), (.5, .995), .032, base)
        elif form in ('labrador', 'gale', 'willow'):
            # Upright leathery leaves, flared gale tips and long willow blades.
            width, reach = {'labrador': (.048, .255), 'gale': (.072, .244),
                            'willow': (.044, .314)}[form]
            for j in range(5):
                sign = (-1)**(j+tile)
                root = np.array((.5, .04+.131*j))
                tip = root + (sign*(.227-.017*j), .245)
                blade(root, tip, .009, stem, True)
                for k in range(7):
                    p = root+(tip-root)*(.13+.14*k)
                    end = p+(sign*reach*rng.uniform(.63, 1.), .067+(-1)**k*.103)
                    blade(p, np.clip(end, .018, .982), width, base*rng.uniform(.79, 1.22))
        elif form in ('heather', 'crowberry'):
            # Woody, ascending spires with tiny opposite leaves. Only some
            # heather spires carry a terminal raceme of pink bells.
            for j in range(7):
                root = np.array((.5, .04 + .073*j))
                tip = np.array((.5 + (-1)**j*(.39-.041*j), rng.uniform(.72, .96)))
                blade(root, tip, .009, stem, True)
                for k in range(16):
                    p = root + (tip-root)*(.21+.049*k)
                    end = p + ((-1)**k*rng.uniform(.035, .077), .053)
                    bloom = form == 'heather' and tile != 0 and k > 10 and (j+tile)%3
                    tint = np.array((.843, .53, .767)) if bloom else base
                    blade(p, np.clip(end, .018, .987), .024 if bloom else .016,
                          tint*rng.uniform(.78, 1.17)*(.77 + .022*k))
        else:
            # Alternating lateral twigs with small, staggered oval leaves.
            for j in range(10):
                sign = (-1)**(j + tile)
                root = np.array((.5, .073 + .083*j))
                tip = root + (sign*rng.uniform(.27, .35)*(1-.032*j), rng.uniform(.09, .15))
                blade(root, tip, .005, stem, True)
                for k in range(7):
                    p = root + (tip-root) * (.16 + .14*k)
                    end = p + (sign*rng.uniform(.05, .097), (-1)**k*rng.uniform(.065, .109))
                    tint = base + np.array((.081, .058, -.055))*rng.uniform(-.46, 1)
                    blade(p, np.clip(end, .025, .975), rng.uniform(.029, .042) * (1.19 if form == "lingonberry" else 1),
                          tint * rng.uniform(.78, 1.23) * (.84 + .033*j))
            for j in range(6):
                blade((.5, .66 + .054*j), (.5 + (-1)**j*.098, .76 + .046*j),
                      .041, base*rng.uniform(.96, 1.29))
    trees.png(out / f'{form}_foliage.png', image)
    trees.png(out / f'{form}_normal.png', normal)
    bark = np.ones((256, 256, 4), np.float32)
    grain = land.field(np.random.default_rng(413), 256, 48)
    bark[..., :3] = (.94 + .10*grain[..., None]) * (stem if fern else (.33, .25, .13))
    if not fern:
        # A tiny bloom-blue swatch for solid berries in the same opaque primitive.
        bark[112:144, 200:232, :3] = (.84, .07, .048) if form == "lingonberry" else (.21, .29, .46)
    if form == 'labrador':
        bark[112:144, 200:232, :3] = (1., .974, .841)
    trees.png(out / f'{form}_bark.png', bark)
    return image[..., 3]


def assemble(mesh, name, dims=None):
    obj = mesh.make_object(name, mesh.vertices, mesh.faces, mesh.uv, mesh.normals,
                           mesh.colors, mesh.slots)
    if dims:
        w, d, h = dims
        land.fit_mesh(obj, (w, d, h - FOOT), FOOT)
    return obj


def shoot(mesh, a, b, radius):
    # Three tapered sides meet at the node where the leaf petioles take over.
    axis = (b-a).normalized()
    x = axis.orthogonal().normalized()
    y = axis.cross(x)
    ring = [x*math.cos(t) + y*math.sin(t) for t in (0, TAU/3, -TAU/3)]
    for j, n in enumerate(ring):
        m = ring[j-1]
        mesh.face([a + m*radius, a + n*radius, b], [(0, 0), (.32, 0), (.16, 1)],
                  [m, n, (m+n).normalized()], [(1, 1, 1, 1)]*3, 0)


def berry(mesh, p, radius=.011):
    ring = [radial(i*TAU/4) for i in range(4)]
    for i, n in enumerate(ring):
        for pole, a, b in [(UP, ring[i-1], n), (-UP, n, ring[i-1])]:
            normals = [pole, a, b]
            mesh.face([p + v*radius for v in normals], [(.84, .5)]*3, normals,
                      [(1, 1, 1, 1)]*3, 0)


def bilberry(out, alpha, variant, reduced):
    width, depth, height, count = [(1.48, 1.23, .29, 16), (1.85, 1.48, .43, 19),
                                   (2.16, 1.32, .36, 21), (1.87, 1.61, .15, 23)][variant]
    carpet = variant == 3
    mesh = trees.Tree('bilberry', out, alpha)
    rng = random.Random(3701 + variant)
    for i in range(count):
        a = i * 2.399963 + rng.uniform(-.25, .25)
        r = (i / count)**(.45 if carpet else .61)
        reach = r * (.77 + .17*math.sin(3*a+variant) + .09*math.cos(5*a))
        root = radial(a) * reach + UP*FOOT
        h = (1 - .58*r*r) * rng.uniform(.58, 1.17)
        fork = root + radial(a+.8)*.055 + UP*(.095*h - FOOT)
        tip = fork + radial(a)*.09 + UP*(.16*h)
        shoot(mesh, root, fork, .014 if reduced else .009)
        if not reduced:
            shoot(mesh, fork, tip, .006)
        for j in ((1,) if r > .88 else (0, 1) if carpet else (0, 1, 2)):
            phi = a + (j-1)*1.94 + rng.uniform(-.3, .3)
            end = fork + radial(phi)*rng.uniform(.09, .16) + UP*(.09*h)
            if j != 1 and not reduced:
                shoot(mesh, fork, end, .005)
                if not carpet and j == 0 and i in (3, 7, 10):
                    berry(mesh, end - UP*.009)
            # Keep every fork direction at distance. A broad spray replaces the
            # three sprays along each branch, including the low lateral carpet.
            for k in range(1 if reduced else 3):
                start = fork if reduced else fork.lerp(end if j != 1 else tip, (.05, .49, .85)[k])
                angle = phi + (0, 1.26, -1.18)[k]
                axis = (radial(angle)*(.81 if k != 2 else .44) + UP*h).normalized()
                length = (.38 if reduced else .266) * h**.32
                w = (.35 if carpet else .46) if reduced else .239
                w *= h**.23
                # Sprays face the sky. A crown at the fork makes the two halves
                # of a near-vertical shoot switch shading hemispheres.
                mesh.card(start + axis*length, -axis, w, length, .52*math.sin(i+3*j+k),
                          (i+j+k) % 4, fork-UP*.36)
                shade = min(1., .72 + .26*h + .05*(1 if reduced else k))
                mesh.colors[-4:] = [(shade, shade, shade, 1)] * 4
    return assemble(mesh, f'bilberry_{variant}' + ('_lod1' if reduced else ''),
                    (width, depth, height))


def dwarf_shrub(form, out, alpha, variant, reduced):
    _, spread, height, count = SHRUBS[form]
    mesh = trees.Tree(form, out, alpha)
    rng = random.Random(7731 + 47*variant + count)
    upright = form == 'heather'
    lean = (.24 if reduced else .31) if upright else 1.08
    spray_width = ((.11, .106, .11)[variant] if reduced else .083) if upright else (.436 if reduced else .192)
    for i in range(count):
        a = i*2.399963 + rng.uniform(-.27, .27)
        r = (i/count)**.63
        h = (1-.48*r*r)*rng.uniform(.81, 1.12)
        root = radial(a)*r*(.32 if upright else .46) + UP*FOOT
        fork = root + radial(a)*.045 + UP*((.094 if upright else .054)*h - FOOT)
        shoot(mesh, root, fork, .009)
        for j in (-1, 1):
            phi = a + j*rng.uniform(.82, 1.36)
            end = fork + radial(phi)*.082 + UP*(.185 if upright else .07)*h
            if not reduced:
                shoot(mesh, fork, end, .005)
                if form == 'lingonberry' and i in (2, 6, 9) and j == 1:
                    berry(mesh, end)
            if form == 'labrador' and i in (0, 3, 5, 8) and j == 1:
                head = fork + (radial(phi)*lean + UP*h).normalized()*(.361 if reduced else .235)*h**.38
                berry(mesh, head, .042 if reduced else .032)
                if not reduced:
                    berry(mesh, head+radial(a)*.033+UP*.009, .026)
                    berry(mesh, head-radial(a)*.03, .026)
            for k in range(1 if reduced else 3):
                start = fork.lerp(end, (0., .51, .93)[k])
                angle = phi + (0., 1.18, -.82)[k]
                axis = (radial(angle)*lean + UP*h).normalized()
                length = ((.345 if reduced else .175) if upright else (.368 if reduced else .235))*h**.38
                width = spray_width*h**.24
                mesh.card(start + axis*length, -axis, width, length,
                          .34*math.sin(3*i+j+k), (i+j+k)%4, fork-UP*.28)
                shade = min(1., .63+.29*h+.067*(1 if reduced else k))
                mesh.colors[-4:] = [(shade, shade, shade, 1)]*4
    return assemble(mesh, f'{form}_{variant}' + ('_lod1' if reduced else ''),
                    (spread*(.82+.09*variant), spread*(.78, .65, .84)[variant],
                     height*(.88, 1., .96)[variant]))


def fern(out, alpha, variant, reduced):
    width, depth, height, count = [(.78, .68, .47, 8), (1.03, .94, .72, 10),
                                   (1.28, 1.13, .86, 11)][variant]
    mesh = trees.Tree('fern', out, alpha)
    rng = random.Random(906 + variant)
    for i in range(count):
        a = i*2.399963 + rng.uniform(-.24, .24)
        outward, side = radial(a), radial(a + math.pi/2)
        r = (i+.5)/count
        reach = (.22 + .49*r) * rng.uniform(.86, 1.17)
        h = (1.02 - .33*r) * rng.uniform(.86, 1.15)
        curl = .34 + .55*r + .07*math.sin(5*i+variant)
        root = outward*.042 + UP*FOOT
        start = root + UP*.13 + outward*.042
        shoot(mesh, root, start, .012)
        # Spend the third span on the arching outer fronds so the silhouette
        # survives the bend. Inner, upright fronds need only two spans.
        steps = 2 + int(r > .5) if reduced else 5
        # Both halves share the curved rachis. Tilt and twist increase towards the apex.
        rows = []
        for j in range(steps+1):
            t = j / steps
            p = start + outward*reach*(.32*t+.68*t*t) + UP*h*(1.67*t-curl*t*t*1.56)
            tangent = outward*reach*(.32+1.36*t) + UP*h*(1.67-3.12*curl*t)
            n = tangent.cross(side).normalized()
            across = (side + n*.38*math.sin(t*3+i)).normalized()
            row = []
            for s in ((-1, 1) if reduced else (-1, 0, 1)):
                pos = p + across*s*(.124 if reduced else .134) + n*(abs(s)*.036 if not reduced else 0)
                uv = ((i%2 + .5 + .5*s)*.5, t)
                shade = min(1., .59 + .38*t + .08*math.sin(i))
                row.append((pos, uv, (n + UP*.25 - across*s*.28).normalized(),
                            (shade, shade, shade, 1)))
            rows.append(row)
        for lower, upper in zip(rows, rows[1:]):
            for k in range(len(lower)-1):
                corners = (lower[k], upper[k], upper[k+1], lower[k+1])
                mesh.face(*zip(*corners), 1)
    return assemble(mesh, f'fern_{variant}' + ('_lod1' if reduced else ''),
                    (width, depth, height))


def surface_material(out):
    """Pack granite, feather moss and split wood into one opaque material."""
    rng = np.random.default_rng(991)
    n = 1024
    rgba = np.ones((n*2, n*2, 4), np.float32)
    normal = np.ones_like(rgba)

    def tile(y, x, rgb, relief):
        area = np.s_[y:y+rgb.shape[0], x:x+rgb.shape[1], :3]
        rgba[area] = rgb
        dy, dx = np.gradient(relief)
        ns = np.stack((-dx, -dy, np.ones_like(dx)), -1)
        normal[area] = .5 + .5*ns/np.linalg.norm(ns, axis=-1, keepdims=True)

    broad, mottling, fleck, grain = [land.field(rng, n, f) for f in (5, 23, 86, 340)]
    # Ragged colonies with pale outer rims and darker centres.
    island = .64*broad + .49*mottling + .39*fleck + .23*grain
    cover = np.clip((island-.78)*7, 0, 1)
    mineral = .40 + .037*broad + .055*mottling + .04*fleck + .075*grain
    pale = .63 + .12*np.exp(-((island-1)**2)/.045) + .059*grain
    stone = (mineral*(1-cover))[..., None] * np.array((1., .99, .965))
    stone += (pale*cover)[..., None] * np.array((.91, 1., .915))
    tile(0, 0, stone, .76*mottling + .45*fleck + .24*grain + .46*cover)

    tips = land.field(rng, n, 205)
    pile = .68 + .061*broad + .042*mottling + .058*fleck + .089*tips + .102*grain
    tile(0, n, np.repeat(pile[..., None], 3, axis=2), .41*fleck + .36*tips + .27*grain)

    y, x = np.mgrid[:n, :n*2]
    warp = np.tile(.9*broad + .26*mottling + .07*fleck, (1, 2))
    cracks = np.abs(np.sin(.087*y + .004*x + warp))
    split = np.clip(1-5*cracks, 0, 1)
    fibre = np.sin(.51*y + warp*4 + .011*x)
    rot = np.clip(np.tile(.67*mottling + .35*fleck + .19*grain, (1, 2)) + .43*warp, 0, 1)
    wood = .56 + .084*warp + .067*fibre - .32*split + .079*np.tile(grain, (1, 2)) - .18*rot
    tile(n, 0, wood[..., None]*np.array((1., .874, .725)), wood*2 - 1.7*split)
    # Reuse the landscape node graph without ever writing over its rock tiles.
    with tempfile.TemporaryDirectory(dir=out) as folder:
        folder = Path(folder)
        trees.png(folder/'rock_albedo.png', rgba)
        trees.png(folder/'rock_normal.png', normal)
        mat = land.rock_material(folder)
        for node in mat.node_tree.nodes:
            if node.type == 'TEX_IMAGE':
                src = Path(node.image.filepath)
                dst = out / src.name.replace('rock_', 'understory_')
                src.replace(dst)
                node.image.filepath = str(dst)
                node.image.name = dst.name
    return mat


class Opaque(trees.Tree):
    """Use the existing opaque stone shader and its vertex RGB for the cushions."""
    def __init__(self, mat, stone=None):
        self.vertices, self.faces, self.uv = [], [], []
        self.normals, self.colors, self.slots = [], [], []
        self.materials = [mat]
        if stone:
            colors = stone.color_attributes['CrownAO'].data
            for poly in stone.polygons:
                loops = poly.loop_indices
                self.face([stone.vertices[v].co.copy() for v in poly.vertices],
                          [stone.uv_layers.active.data[i].uv.copy() for i in loops],
                          [stone.corner_normals[i].vector.copy() for i in loops],
                          [tuple(colors[i].color) for i in loops], 0)

    def surface(self, *corners):
        points, normals, colors = zip(*corners)
        # Keep a continuous projection across the whole cushion.
        uv = [(.75 + .145*p.x, .25 + .145*p.y) for p in points]
        self.face(points, uv, normals, colors, 0)

    def cushion(self, peak, *rings):
        for j in range(len(rings[0])):
            self.surface(peak, rings[0][j-1], rings[0][j])
            for inner, outer in zip(rings, rings[1:]):
                self.surface(inner[j-1], outer[j-1], outer[j], inner[j])


def moss_color(tint, value):
    return (*np.clip(tint * value, 0, 1), 1)


# Dimensions and linear vertex tints on the shared fibrous atlas. The
# sphagnum grades from wet peat at the foot to chartreuse and rust at the tips.
CUSHIONS = {
    'drymoss': [(1.47, 1.12, .063, (.29, .29, .057)), (1.17, .88, .076, (.23, .266, .048))],
    'sphagnum': [(1.56, 1.25, .26, (.22, .45, .046)), (1.95, 1.53, .355, (.413, .565, .058)),
                 (1.09, .92, .18, (.53, .091, .037)), (1.65, 1.29, .114, (.245, .419, .065)),
                 (1.57, 1.24, .106, (.438, .53, .125))],
}
BUDGET.update({form: (100, 220) for form in CUSHIONS})


def cushion_colony(form, mat, variant, reduced):
    width, depth, height, color = CUSHIONS[form][variant]
    mesh = Opaque(mat)
    # Overlapping heads and a trailing smaller lobe. Keep the same crest
    # and footprint on the coarse mesh, merging the fine rim into the skirt.
    for i in range(4):
        # The pale lawn shares the wet lawn's profile.
        a = (3 if form == 'sphagnum' and variant == 4 else variant)*1.76 + 2.4*i
        c = radial(a)*(.0, .39, .46, .57)[i]
        radius = (.51, .41, .34, .247)[i]
        h = height*(1., .84, .74, .55)[i]
        tint = np.array(color)*(.97+.119*math.cos(i*4+variant))
        peak = (c + UP*h, UP, moss_color(tint, 1.16))
        rim, skirt, top = [], [], []
        count = 6 if reduced else 9
        for j in range(count):
            angle = a + TAU*j/count
            d = radial(angle)
            r = radius*(1+.138*math.cos(3*angle+i)+.09*math.sin(5*angle))
            tip = c + d*r*(.77 if reduced else .66) + UP*h*(.8+.119*math.sin(7*angle))
            n = (UP+d*.47).normalized()
            top.append((tip, n, moss_color(tint, .94+.12*math.sin(j*4))))
            foot = c + d*r
            rim.append((foot + UP*h*.27, (UP+d).normalized(), moss_color(tint, .51)))
            skirt.append((foot+d*.04 + UP*(FOOT if j == 0 or not reduced else -.009),
                          (UP+d*2).normalized(), moss_color(tint, .19)))
            if not reduced:
                side = UP.cross(d)*.034
                crest = tip + d*.044 + UP*min(.032, h*.29)
                mesh.surface((tip+side-UP*.012, n, moss_color(tint, .75)),
                             (tip-side-UP*.012, n, moss_color(tint, .84)),
                             (crest, n, moss_color(tint, 1.32)))
        mesh.cushion(peak, top, *([] if reduced else [rim]), skirt)
    return assemble(mesh, f'{form}_{variant}' + ('_lod1' if reduced else ''), (width, depth, height))


BUDGET.update(lichen=(180, 220), pool=(100, 160))


def lichen(mat, variant, reduced):
    # Five separate heads, pinched back under the rim. Short forked tips
    # stand proud of each crown, with a much darker stem in the gaps.
    mesh = Opaque(mat)
    tint = np.array([(.74, .79, .64), (.55, .68, .565), (.68, .72, .51)][variant])
    count = 5 if reduced else 6
    for i in range(5):
        a = variant*1.95 + 2.4*i
        c = radial(a)*(.0, .246, .278, .319, .351)[i]*(.90 if reduced else 1.)
        radius = (.17, .156, .132, .105, .122)[i]
        h = (.101, .088, .073, .062, .081)[i]
        peak = (c+UP*h, UP, moss_color(tint, 1.23))
        top, rim, foot = [], [], []
        for j in range(count):
            angle = a + TAU*j/count
            d = radial(angle)
            r = radius*(1+.11*math.sin(3*angle+i))
            n = (UP+d*.78).normalized()
            p = c+d*r*.68+UP*h*(.86+.12*math.sin(4*angle))
            top.append((p, n, moss_color(tint, 1+.17*math.sin(4*j+i))))
            rim.append((c+d*r+UP*h*.43, d, moss_color(tint, .41)))
            foot.append((c+d*r*.54+UP*(FOOT if j == 0 else -.006), d, moss_color(tint, .052)))
            if not reduced:
                side = UP.cross(d)*.016
                for sign in (-1, 1):
                    end = p+d*.012+UP*.024+side*sign
                    mesh.surface((p-side-UP*.011, n, moss_color(tint, .59)),
                                 (p+side-UP*.011, n, moss_color(tint, .71)),
                                 (end, n, moss_color(tint, 1.32)))
        if reduced:
            mesh.cushion(peak, rim, foot)
        else:
            mesh.cushion(peak, top, rim, foot)
        if not reduced:
            for j in (0, 3):
                p, n, color = top[j]
                mesh.surface(peak, top[j], (p.lerp(c, .4)+UP*.061, n, color))
    return assemble(mesh, f'lichen_{variant}' + ('_lod1' if reduced else ''),
                    [(.94, .76, .12), (.76, .68, .105), (1.12, .73, .118)][variant])


def smooth_surface(mesh, scale=.00062):
    # Neutral, low-relief texels in the fibrous atlas. Keep a nonzero
    # gradient for tangent generation without projecting moss onto leaves.
    mesh.uv = [(.67651+scale*x, .05493+scale*y) for x, y, _ in mesh.vertices]


def pool(mat, variant, reduced):
    # A level meniscus above the peat. Compress UVs to a smooth part of
    # the atlas and shade down towards a submerged, scalloped lip.
    wet = bpy.data.materials.get('peat_water')
    if not wet:
        wet = mat.copy()
        wet.name = 'peat_water'
        nodes = wet.node_tree.nodes
        nodes.get('Principled BSDF').inputs['Roughness'].default_value = .24
        nodes.get('Normal Map').inputs['Strength'].default_value = .04
    mesh = Opaque(wet)
    rim, bank, skirt = [], [], []
    count = 9 if reduced else 28
    for j in range(count):
        a = TAU*j/count
        r = .61+.123*math.sin(3*a+variant)+.075*math.cos(5*a+2*variant)+.037*math.sin(8*a)
        p = radial(a)*r
        rim.append((p+UP*.043, UP, (.032, .062, .069, 1)))
        moss = .5+.5*math.sin(7*a+variant)
        lip = p+radial(a)*(.034+.023*moss)+UP*(.055+.027*moss)
        bank.append((lip, UP, (.056+.14*moss, .04+.19*moss, .021, 1)))
        skirt.append((p*1.27+UP*FOOT, UP, (.023, .017, .008, 1)))
    mesh.cushion((UP*.043, UP, (.062, .101, .132, 1)), rim, bank, skirt)
    smooth_surface(mesh)
    return assemble(mesh, f'pool_{variant}' + ('_lod1' if reduced else ''),
                    [(1.78, 1.32, .082), (1.42, 1.08, .08)][variant])


def duff(mat, variant, reduced):
    """Sandy pine litter with paired needles, and the low peat bed between hummocks."""
    mesh = Opaque(mat)
    rng = random.Random(689 + variant)
    wet = variant == 1
    tint = np.array((.044, .034, .019) if wet else (.411, .282, .161))
    count = 11 if reduced else 19
    rim, edge = [], []
    for j in range(count):
        a = TAU*j/count
        d = radial(a)
        r = .47+.068*math.sin(5*a)+.091*math.sin(3*a+1)
        n = (UP+d*.13).normalized()
        rim.append((d*r + UP*(.022+.006*math.cos(a*4)), n, moss_color(tint, .78+.25*math.sin(7*a))))
        edge.append((d*r*1.23 + UP*FOOT, n, moss_color(tint, .37)))
    mesh.cushion((UP*(.014 if wet else .029), UP, moss_color(tint, .64 if wet else 1.1)), rim, edge)
    # Needles lie over the sandy crown and trail off into the litter.
    for i in range(66):
        a = rng.uniform(0, TAU)
        p = radial(a)*rng.uniform(.06, .55) + UP*rng.uniform(.023, .034)
        yaw = rng.uniform(0, TAU)
        size = rng.uniform(.066, .169)
        color = moss_color(np.array((.92, .596, .227)), rng.uniform(.55, 1.42)*(.39 if wet else 1))
        if reduced and i >= 14:
            continue
        for angle in (yaw, yaw+.38):
            side = radial(angle+TAU/4)*(.011 if reduced else .0052)
            mesh.surface((p-side, UP, color), (p+radial(angle)*size+UP*.006, UP, color),
                         (p+side, UP, color))
    return assemble(mesh, f'duff_{variant}' + ('_lod1' if reduced else ''),
                    (1.13, .93, .039) if not wet else (1.42, 1.24, .035))


BUDGET.update(duff=(100, 220), sedge=(80, 150), horsetail=(160, 240),
              cotton=(200, 320), tussock=(140, 180))


def stalk(mesh, start, end, radius):
    shoot(mesh, start, end, radius)
    mesh.uv[-9:] = [(.62, .04), (.65, .04), (.64, .44)]*3
    mesh.colors[-9:] = [(.21, .29, .039, 1)]*9


def flower(mesh, centre, radius, height, tint, sides, lobes=False):
    # Closed head with scalloped petals on open flowers and a smooth rim on tufts.
    ring = []
    for j in range(sides):
        d = radial(TAU*j/sides)
        edge = 1-.33*(j%2) if lobes else 1.
        p = centre + d*(radius*edge) + UP*height*(.24*math.sin(5*j))
        ring.append((p, (d+UP*.54).normalized(), moss_color(tint, .93+.12*math.sin(4*j))))
    for j in range(sides):
        mesh.surface((centre+UP*height, UP, moss_color(tint, 1.)), ring[j-1], ring[j])
        mesh.surface((centre-UP*height, -UP, moss_color(tint, .56)), ring[j], ring[j-1])


def cotton(mat, variant, reduced):
    mesh = blades(mat, variant, reduced, (.013, .01595)[variant], (.423, .54, .094))
    for j in range(4):
        d = radial(2.4*j+variant)
        root = d*.053+UP*FOOT
        tip = d*(.08+.042*j)+UP*(.649-.062*j+.033*math.sin(variant+j))
        stalk(mesh, root, tip, .009)
        # Rounded cotton tufts with loose, uneven shoulders.
        if reduced:
            flower(mesh, tip, .034, .042, np.array((1., 1., .86)), 4)
            continue
        top, bottom = [], []
        for k in range(8):
            axis = radial(TAU*k/8)
            offset = axis*(.026+.003*math.sin(5*k+j))
            top.append((tip+offset+UP*(.018+.006*math.cos(3*k)),
                        (axis+UP).normalized(), (1., 1., .91, 1)))
            bottom.append((tip+offset-UP*.014, axis, (.84, .83, .72, 1)))
        mesh.cushion((tip+UP*.039, UP, (1., 1., .96, 1)), top, bottom)
        for k in range(8):
            mesh.surface((tip-UP*.036, -UP, (.69, .65, .56, 1)), bottom[k], bottom[k-1])
    smooth_surface(mesh)
    return assemble(mesh, f'cotton_{variant}' + ('_lod1' if reduced else ''),
                    [(.65, .59, .68), (.71, .66, .55)][variant])


def tussock(mat, variant, reduced):
    mesh = blades(mat, variant, reduced, (.0132, .0136)[variant], (.495, .548, .137), stool=.132)
    return assemble(mesh, f'tussock_{variant}' + ('_lod1' if reduced else ''),
                    [(.95, .84, .76), (1.12, .98, .93)][variant])


def sedge(mat, variant, reduced):
    mesh = blades(mat, variant, reduced, (.01355, .0139)[variant], (.36, .511, .064))
    return assemble(mesh, f'sedge_{variant}' + ('_lod1' if reduced else ''),
                    [(.62, .53, .42), (.78, .65, .56)][variant])


def blades(mat, variant, reduced, coarse_width, color, stool=.053):
    """Arching blades from a tight stool. Keep both upright and trailing leaves."""
    mesh = Opaque(mat)
    for i in range(15 if reduced else 28):
        angle = i*2.399963 + variant
        d = radial(angle)
        r = (i*11 % 28)/28
        side = UP.cross(d)*(coarse_width if reduced else .008)
        base = d*stool*r + UP*FOOT
        h = (.44+.073*math.sin(5*i+variant))*(1-.46*r)
        tint = np.array(color)*(.84+.16*math.cos(3*i))
        prev = None
        for t in ((0, .56, 1) if reduced else (0, .36, .72, 1)):
            p = base + d*(.047+.30*r)*t*t + UP*h*t*(1.73-(.61+.62*r)*t)
            n = (UP*.68-d*(1.3-2*r*t)).normalized()
            col = moss_color(tint, .27+.84*t)
            edge = side*(1-.41*t)
            pair = ((p+edge, n, col), (p-edge, n, col))
            if t == 1:
                mesh.surface(*prev, (p, n, col))
            elif prev:
                mesh.surface(*prev, pair[1], pair[0])
            prev = pair
    return mesh


def horsetail(mat, variant, reduced):
    """Tapered jointed stems with stacked radial whorls above the wet gaps."""
    mesh = Opaque(mat)
    for i in range(9):
        d = radial(2.4*i+variant)
        root = d*(.095*math.sqrt(i)) + UP*FOOT
        end = root + d*.025 + UP*(.78-.028*i+.062*math.sin(5*i+variant))
        stalk(mesh, root, end, .014 if reduced else .013)
        for j in ((0, 3) if reduced else range(5)):
            p = root.lerp(end, .42+.12*j)
            count = 2 if reduced else 4
            for k in range(count):
                axis = radial(i + j*1.1 + TAU*k/count)
                tip = p + axis*(.143-.017*j) + UP*(.013+.011*j)
                side = UP.cross(axis)*((.0144, .0206)[variant] if reduced else .006)
                n = (UP-axis*.3).normalized()
                mesh.surface((p-side, n, (.23, .36, .038, 1)), (tip, n, (.57, .71, .103, 1)),
                             (p+side, n, (.29, .42, .05, 1)))
    return assemble(mesh, f'horsetail_{variant}' + ('_lod1' if reduced else ''),
                    [(.76, .64, .79), (.64, .57, .62)][variant])


# Colony span, height, shoots, leaves per shoot and linear colour.
HERBS = {
    'cranesbill': (1.12, .53, 6, 3, (.172, .39, .041)),
    'valleylily': (.91, .30, 6, 2, (.236, .49, .067)),
    'anemone': (.89, .225, 6, 3, (.247, .443, .061)),
    'maylily': (.83, .192, 7, 2, (.188, .359, .055)),
    'meadowsweet': (1.03, 1.04, 4, 5, (.229, .38, .048)),
}
BUDGET.update({form: (250, 560) for form in HERBS})


def herb_leaf(mesh, form, base, angle, reach, rise, tint, reduced):
    # A folded midrib with independently scalloped margins. The reduced
    # blade keeps the arch, the broad shoulders and the pointed end.
    d = radial(angle)
    across = UP.cross(d)
    lobed = form in ('cranesbill', 'anemone')
    width = {'cranesbill': .65, 'anemone': .54, 'valleylily': .26,
             'maylily': .47, 'meadowsweet': .38}[form]
    if reduced:
        profile = (.94, .94)
    elif lobed:
        profile = (.58, .98, .72, 1., .55, .61)
    elif form == 'maylily':
        profile = (.95, 1., .76, .46)
    else:
        profile = (.59, .93, 1., .65)
    left = right = mid = (base, UP, moss_color(tint, .41))
    for j, w in enumerate((*profile, 0)):
        t = (j+1)/(len(profile)+1)
        p = base+d*reach*t + UP*(rise*t+reach*.34*math.sin(math.pi*t))
        n = (UP-d*(rise/reach+1.07*math.cos(math.pi*t))).normalized()
        centre = (p, n, moss_color(tint, .96+.53*t))
        if not w:
            if reduced:
                mesh.surface(right, centre, left)
            else:
                mesh.surface(right, centre, mid)
                mesh.surface(mid, centre, left)
            break
        edge = across*reach*width*w
        if reduced and lobed:
            edge *= .974
        if form == 'maylily' and j == 0:
            p -= d*.15*reach
        # Fold around a lighter vein, twisting the two margins as the blade opens.
        p += n*(.13*reach*w*math.sin(math.pi*t))
        edge += n*(.11*reach*w*math.sin(angle+3*t))
        l = (p+edge, (n-across*.32).normalized(), moss_color(tint, .51+.33*t))
        r = (p-edge, (n+across*.32).normalized(), moss_color(tint, .46+.34*t))
        if reduced:
            if j:
                mesh.surface(right, r, l, left)
            else:
                mesh.surface(mid, r, l)
        elif j:
            mesh.surface(right, r, centre, mid)
            mesh.surface(mid, centre, l, left)
        else:
            mesh.surface(mid, r, centre)
            mesh.surface(mid, centre, l)
        left, right, mid = l, r, centre


def herb(form, mat, variant, reduced):
    span, height, count, leaves, color = HERBS[form]
    mesh = Opaque(mat)
    rng = random.Random(6811+variant+count)
    tall = form == 'meadowsweet'
    lily = form == 'valleylily'
    for i in range(count):
        a = i*2.399963+variant+rng.uniform(-.24, .24)
        root = radial(a)*(.39*math.sqrt(i/count))+UP*FOOT
        h = height*rng.uniform(.72, 1.03)
        tip = root + radial(a)*.078 + UP*(h-FOOT)
        flowering = i%3 == variant
        end = tip if flowering else root.lerp(tip, .69 if not lily else .32)
        stalk(mesh, root, end, .009)
        for j in range(leaves):
            t = (.26+j*.10 if tall else .23+j*.06 if lily else .47+j*.09)
            angle = a+j*2.65+rng.uniform(-.25, .25)
            reach = rng.uniform(.151, .245)*(.82 if form == 'maylily' else 1.)
            rise = h*(.63 if lily else rng.uniform(.06, .23))
            herb_leaf(mesh, form, root.lerp(tip, t), angle, reach, rise,
                      np.array(color)*rng.uniform(.76, 1.21), reduced)
        if not flowering:
            continue
        tint = np.array((.64, .264, .97) if form == 'cranesbill' else (1., .985, .81))
        if tall or lily:
            for j in range(5 if not reduced else 2):
                d = radial(a+2.4*j)
                node = tip.lerp(root, .023*j*(2 if reduced else 1)/(h-FOOT))
                if tall:
                    p = node+d*(.035*math.sqrt(j))
                    if j:
                        stalk(mesh, node.lerp(root, .068), p, .005)
                    flower(mesh, p, .058 if reduced else .036, .021, tint, 4 if reduced else 7)
                    if not reduced:
                        flower(mesh, p+UP*.015+d*.017, .021, .017, tint, 3)
                else:
                    flower(mesh, node+d*.008, .019 if reduced else .013, .017,
                           tint, 4 if reduced else 7)
        else:
            radius = .019 if form == 'maylily' else .043
            flower(mesh, tip, radius, .013, tint, 4 if reduced else 12, True)
    smooth_surface(mesh, .009)
    return assemble(mesh, f'{form}_{variant}' + ('_lod1' if reduced else ''),
                    (span*(.94+.06*variant), span*(.85-.12*variant), height*(.86+.14*variant)))


def hummock(mat, variant, reduced):
    width, depth, height = [(.82, .64, .085), (1.84, 1.28, .146), (1.29, .96, .112)][variant]
    mesh = Opaque(mat)
    for i in range(2):
        a = variant*1.6 + i*2.3
        centre = radial(a)*(.65 if i else 0)
        radius = .48 if i else .71
        h = height*(.73 if i else 1.)
        tint = np.array((.33, .42, .265) if variant == 2 and i else
                        (.201 + .038*i, .247 + .033*i, .043)) * (1., .80, .94)[variant]
        peak = (centre + UP*h, UP, moss_color(tint, 1.08))
        shoulder, skirt, edge = [], [], []
        count = 12 if reduced else 18
        for j in range(count):
            angle = (variant*1.6 + 2.3 + i*math.pi if reduced else a) + TAU*j/count
            d = radial(angle)
            length = radius*(1 + .14*math.cos(3*angle+i) + .095*math.sin(5*angle-variant))
            wave = .77 + .078*math.sin(4*angle+i)
            top = centre + d*length*.58 + UP*h*wave
            shoulder.append((top, (UP+d*.19).normalized(), moss_color(tint, .93)))
            rim = centre + d*length
            skirt.append((rim + UP*h*.21, (UP+d*.58).normalized(), moss_color(tint, .55)))
            # Keep the visible outline when the middle ring disappears. The
            # inward edge between lobes still extends to full rooting depth.
            z = -.012 if reduced and j != 0 else FOOT
            edge.append((rim + d*length*.12 + UP*z,
                         (UP+d*.8).normalized(), moss_color(tint, .35)))
            if not reduced:
                # Low, trailing tongues rooted in the outer skirt.
                tip = rim + d*(.054 + .027*math.cos(7*angle)) - UP*.004
                side = UP.cross(d)*.016
                root = rim - d*.045 + UP*h*.34
                normal = (UP+d*.36).normalized()
                mesh.surface((root-side, normal, moss_color(tint, .74)),
                             (tip, normal, moss_color(tint, .36)),
                             (root+side, normal, moss_color(tint, .78)))
        mesh.cushion(peak, shoulder, *([] if reduced else [skirt]), edge)
    return assemble(mesh, f'moss_{variant}' + ('_lod1' if reduced else ''), (width, depth, height))


def cap_sites(stone, variant):
    """Grow clustered islands around the summit and local concavities."""
    rng = random.Random(1337 + variant)
    _, depth, height = land.ROCK_DIMS[variant]
    neighbours = [[] for _ in stone.vertices]
    for e in stone.edges:
        i, j = e.vertices
        neighbours[i].append(stone.vertices[j].co)
        neighbours[j].append(stone.vertices[i].co)
    candidates = []
    for v in stone.vertices:
        if v.normal.z < .29 or v.co.z < .42*height:
            continue
        ring = neighbours[v.index]
        hollow = (sum(ring, Vector()) / len(ring) - v.co).dot(v.normal)
        candidates.append((hollow/depth + .035*rng.random(), v))
    summit = max(stone.vertices, key=lambda v: v.co.z)
    seeds = [summit]
    for _, v in sorted(candidates, key=lambda pair: -pair[0]):
        if all((v.co-c.co).length > .32*depth for c in seeds):
            seeds.append(v)
        if len(seeds) == 3:
            break
    sites = []
    for i in range(12 + variant % 3):
        v = seeds[i % len(seeds)]
        axis = v.normal.orthogonal().normalized()
        across = v.normal.cross(axis)
        a = 2.4*(i//len(seeds)) + variant
        r = 0 if i < len(seeds) else rng.uniform(.17, .30)*depth
        p = v.co + (axis*math.cos(a) + across*math.sin(a))*r
        size = depth * (rng.uniform(.207, .263) if not r else rng.uniform(.077, .168))
        sites.append((p, size, a))
    return sites


def cap_mesh(stone, sites, mat, name, reduced, lichen_start=None):
    mesh = Opaque(mat, stone)
    stone.calc_loop_triangles()
    bvh = BVHTree.FromPolygons([v.co for v in stone.vertices],
                               [p.vertices[:] for p in stone.loop_triangles], all_triangles=True)
    for i, (p, radius, a) in enumerate(sites):
        centre, n, _, _ = bvh.find_nearest(p)
        x = n.orthogonal().normalized()
        y = n.cross(x)
        tint = np.array((.187, .229, .035)) * (.91 + .23*math.sin(4*i))
        h = min(.036, radius*.16)
        if lichen_start is not None:
            if i >= lichen_start:
                tint = np.array((.63, .69, .50)) * (.86 + .13*math.cos(3*i))
                h = min(.024, radius*.14)
            else:
                tint *= (1.38, 1.28, 1.21)
                h = min(.085, radius*.26)
        peak = (centre + n*h, n, moss_color(tint, 1.26))
        edge, shoulder = [], []
        count = 6 if reduced else 10
        for j in range(count):
            angle = TAU*j/count + a
            d = x*math.cos(angle) + y*math.sin(angle)
            span = radius*(.95 + .23*math.cos(3*angle+i) + .16*math.sin(5*angle))
            if d.z < 0:
                span = min(span, .84*centre.z / -d.z)
            if lichen_start is not None:
                # Stop the cushion at the first deep joint. A single nearest
                # point query at the rim can jump to the opposite lip.
                for step in range(1, 9):
                    _, _, _, gap = bvh.find_nearest(centre + d*(span*step/8))
                    if gap > .16*radius:
                        span *= max(1, step-1)/8
                        break
            # Project back to the actual facets, including after LOD collapse.
            q, normal, _, _ = bvh.find_nearest(centre + d*span)
            # Fade to the olive-grey substrate before the geometry meets it.
            bury = .85 if lichen_start is not None else .055
            edge.append((q - normal*h*bury, normal, (.132, .15, .076, 1)))
            if not reduced:
                s, ns, _, _ = bvh.find_nearest(centre + d*span*.64)
                lift = .68 + .085*math.sin(7*j+i)
                shoulder.append((s + ns*h*lift, (ns+d*.19).normalized(),
                                 moss_color(tint, lift+.14)))
        first = len(mesh.vertices)
        mesh.cushion(peak, *([edge] if reduced else [shoulder, edge]))
        # Map each island in its own tangent plane. A global XY projection
        # stretches the moss vertically on steep faces and the sides of logs.
        scale = .151/radius
        for k in range(first, len(mesh.vertices)):
            offset = mesh.vertices[k] - centre
            mesh.uv[k] = (.75 + scale*offset.dot(x), .25 + scale*offset.dot(y))
    return assemble(mesh, name)


def granite(mat, variant):
    rock = land.build_rock(variant, mat)
    name = f'rock_moss_{variant}'
    stone = rock.data
    _, _, height = land.ROCK_DIMS[variant]
    # Bury the haunches, compressing only the buried portion into the root band.
    sink = height*.20
    for v in stone.vertices:
        z = v.co.z - sink
        v.co.z = z if z > 0 else z*.095/(sink-FOOT)
    stone.update()
    sites = cap_sites(stone, variant)
    scale = .43/max(land.ROCK_DIMS[variant])
    for poly in stone.polygons:
        axis = max(range(3), key=lambda k: abs(poly.normal[k]))
        a, b = ((1, 2), (0, 2), (0, 1))[axis]
        for li in poly.loop_indices:
            p = stone.vertices[stone.loops[li].vertex_index].co
            v = p[b] - (.37*height if b == 2 else 0)
            stone.uv_layers.active.data[li].uv = (.25+p[a]*scale, .25+v*scale)
    for loop in stone.loops:
        p = stone.vertices[loop.vertex_index].co
        # Tint the damp granite under each cushion out past its projected rim.
        dist = min((p-centre).length/r for centre, r, _ in sites)
        damp = max(0, min(1, (1.66-dist)*1.25))
        tint = np.array((.84, .85, .85))*(1-damp) + np.array((.435, .495, .218))*damp
        ao = .51+.49*min(1, max(0, p.z/(height*.36)))
        stone.color_attributes['CrownAO'].data[loop.index].color = moss_color(tint, ao)
    return capped_pair(rock, sites, mat, name)


def capped_pair(rock, sites, mat, name, lichen_start=None):
    full = cap_mesh(rock.data, sites, mat, name, False, lichen_start)
    modifier = rock.modifiers.new('Stone reduction', 'DECIMATE')
    modifier.ratio = .51 if lichen_start is not None else .34
    evaluated = rock.evaluated_get(bpy.context.evaluated_depsgraph_get())
    lod = cap_mesh(evaluated.data, sites, mat, name + '_lod1', True, lichen_start)
    bpy.data.objects.remove(rock, do_unlink=True)
    return full, lod


def bedrock(mat, variant):
    """Two plucked scarps and three glacial pavements, with terminating joints."""
    # Sections across the back, ordered from the steep toe to the buried tail.
    length, breadth, height, skew, joints, bedding = [
        (6.6, 3.65, 1.59, .25, (-.55, .31), None),
        (5.35, 3.18, 1.29, -.36, (.54,), -.08),
        (5.55, 2.67, .182, -.18, (-.39,), .39),
        (4.28, 2.38, .137, .38, (), -.33),
        (3.02, 1.91, .095, -.41, (-.61, .48), None),
    ][variant]
    name = f'bedrock_{variant}'
    us = [-1, -.94, -.79, -.22, .06, .72, .93, 1]
    for joint in joints:
        us.extend([joint-.042, joint, joint+.029, joint+.074])
    us.sort()
    if variant == 0:
        vs = [-1, -.93, -.82, -.77, -.71, -.54, -.37, -.29, -.19, .13, .52, .87, 1]
        profile = [0, .08, .31, .46, .41, .47, .92, 1., .923, .60, .28, .04, 0]
    elif variant == 1:
        vs = [-1, -.87, -.83, -.81, -.68, -.42, -.14, -.08, -.04, .11, .37, .82, 1]
        profile = [0, .26, .81, .87, .96, 1., .92, .91, .74, .66, .35, .055, 0]
    else:
        vs = [-1, -.92, -.73, -.51, -.18, .05, .26, .72, .91, 1]
        if bedding is not None:
            vs = sorted(vs + [bedding-.058, bedding, bedding+.043])
        profile = [(1-v*v)**.83 for v in vs]
    cols, rows = len(us), len(vs)
    vertices, faces, shades = [], [], []
    for j, v in enumerate(vs):
        for i, u in enumerate(us):
            # Shear each joint set and scallop the exposed perimeter. A partial
            # fracture dies out under the unbroken back or at a bedding plane.
            x = u*(1-.23*v*v) + (1-u*u)*(skew*v + .021*math.sin(9*v+variant))
            y = v*(1-.29*u*u+.09*math.sin(7*u+variant)+.048*math.cos(13*u))
            y += (.15*math.sin(3*u+variant) - .13*u)*(1-v*v)
            fault = 0.
            if u in joints:
                reach = (.38-v if u == joints[0] else v+.72)
                fault = .37*min(1., max(0., reach*1.6))
            if v == bedding:
                fault = .42*min(1., max(0., (.35+(-1)**variant*u)*1.8))
            flank = (1-u*u)**(.39 if variant < 2 else .81)
            ridge = .96 + .09*math.cos(5*u+variant) + .049*math.sin(11*u+4*v)
            if (variant == 0 and u < -.55) or (variant == 1 and u > .54):
                ridge -= .31
            z = profile[j]*flank*(ridge-fault)
            vertices.append((x, y, z if 0 < i < cols-1 and 0 < j < rows-1 else -.55))
            shade = (.89+.085*math.cos(14*v+3*u+variant))*(.48+.52*min(1, 3*z))
            shades.append(shade * max(.11, 1-2.1*fault))
            if i and j:
                k = j*cols+i
                faces.extend([(k-cols-1, k-cols, k), (k-cols-1, k, k-1)])
    rim = [*range(cols-1), *range(cols-1, rows*cols-1, cols),
           *range(rows*cols-1, (rows-1)*cols, -1), *range((rows-1)*cols, 0, -cols)]
    faces.extend((len(vertices), rim[i], rim[i-1]) for i in range(len(rim)))
    vertices.append((0, 0, -.55))
    shades.append(.23)
    stone = bpy.data.meshes.new('Slab')
    stone.from_pydata(vertices, [], faces)
    stone.update()
    rock = bpy.data.objects.new('Slab', stone)
    bpy.context.collection.objects.link(rock)
    depth = .105*length
    # Give the skirt its own depth. Scaling the whole section to the buried
    # base would sink most of a shallow pavement under the soil.
    summit = max(v.co.z for v in stone.vertices)
    for vertex in stone.vertices:
        vertex.co.z = height*vertex.co.z/summit if vertex.co.z > 0 else -depth
    stone.update()
    land.fit_mesh(rock, (length, breadth, height+depth), -depth)
    uv = stone.uv_layers.new(name='UVMap')
    color = stone.color_attributes.new(name='CrownAO', type='FLOAT_COLOR', domain='CORNER')
    for poly in stone.polygons:
        poly.use_smooth = True
        axis = max(range(3), key=lambda k: abs(poly.normal[k]))
        a, b = ((1, 2), (0, 2), (0, 1))[axis]
        for li in poly.loop_indices:
            k = stone.loops[li].vertex_index
            p = stone.vertices[k].co
            # Sample different bands of the same granite for adjacent shelves.
            scale = (.45, -.40, .37, -.44, .41)[variant]/length
            uv.data[li].uv = (.25 + scale*p[a], (.25, .20, .32, .215, .28)[variant] + scale*p[b])
            # A weathered olive transition where the back meets the soil.
            exposed = min(1., max(0., p.z/height*3.4))
            tint = np.array((.52, .59, .24))*(1-exposed) + np.array((1., .974, .92))*exposed
            color.data[li].color = moss_color(tint, shades[k])
    # Cluster feather moss on the sheltered lip, lichens in smaller raised
    # colonies along the shoulders. Reproject onto each level's actual faces.
    sites = []
    rng = random.Random(729+variant)
    for k in range(15):
        u, v = rng.uniform(-.75, .75), rng.uniform(-.68, .69)
        if k < 5:
            v = (-.29 if variant == 0 else -.56) + rng.uniform(-.11, .08)
        elif k < 9:
            if joints and (k%2 or bedding is None):
                u = joints[k % len(joints)] + .035
            else:
                v = bedding + .045
        i = min(range(1, cols-1), key=lambda i: abs(us[i]-u))
        j = min(range(1, rows-1), key=lambda j: abs(vs[j]-v))
        p = stone.vertices[j*cols+i].co.copy()
        p.x += rng.uniform(-.09, .09)
        radius = rng.uniform(.071, .125) if k < 9 else rng.uniform(.032, .072)
        sites.append((p, radius*breadth, 2.4*k+variant))
    full, lod = capped_pair(rock, sites, mat, name, lichen_start=9)
    # The low relief is easily lost when coplanar vertices are collapsed.
    # Preserve the summit height without lifting the buried skirt.
    ratio = max(v.co.z for v in full.data.vertices) / max(v.co.z for v in lod.data.vertices)
    for vertex in lod.data.vertices:
        if vertex.co.z > 0:
            vertex.co.z *= ratio
    lod.data.update()
    return full, lod


def fallen_log(mat, variant, reduced):
    """A split snag with sunken belly, fluted rotten wood and two moss runs."""
    mesh = Opaque(mat)
    sides = 8 if reduced else 12
    steps = 6 if reduced else 12
    rings = []
    for j in range(steps+1):
        t = j/steps
        ring = []
        for k in range(sides+1):
            a = k*TAU/sides
            d = Vector((0, math.cos(a), math.sin(a)))
            radius = .123 - .042*t + .012*math.sin(5*a+3*t) + .007*math.cos(3*a-t*19)
            # A longitudinal wound cuts through the front of the bark.
            fissure = max(0, math.cos(a-2.6))**18 * max(0, math.sin(t*7-.8))
            radius *= 1-.39*fissure
            x = 2.67*(t-.5)
            if j in (0, steps):
                x += .071*math.sin(5*a+j/steps) + .045*math.cos(3*a)
            pos = Vector((x, .024*math.sin(8*t), .048-.021*t)) + d*radius
            pos.z = max(-.087, pos.z)
            shade = (.72+.19*math.cos(4*a+2*t)) if d.z > 0 else .44
            shade *= 1-.74*fissure
            ring.append((pos, (.04+.92*t, .52+.46*k/sides), d, (shade,)*3+(1,)))
        rings.append(ring)
    for left, right in zip(rings, rings[1:]):
        for k in range(sides):
            mesh.face(*zip(left[k], left[k+1], right[k+1], right[k]), 0)
    for ring, sign in ((rings[0], -1), (rings[-1], 1)):
        centre = Vector((sign*1.25, 0, .04))
        for k in range(sides):
            a, b = ring[k][0], ring[k+1][0]
            mesh.face([centre, a, b] if sign > 0 else [centre, b, a],
                      [(.5,.8), (.52,.84), (.48,.84)], [Vector((sign,0,0))]*3,
                      [(.28,.22,.16,1), (.94,.86,.75,1), (.91,.79,.64,1)], 0)
    if not reduced:
        # Loose, curling bark scales along the split.
        for j in range(2, 10):
            k = 4 + j%3
            a, b = rings[j][k][0], rings[j][k+1][0]
            c = rings[j+1][k][0]
            n = rings[j][k][2]
            end = c + n*(.016+.012*math.sin(j)) + Vector((.096,0,0))
            mesh.face([a, b, end, c+n*.013], [(.18,.65), (.18,.69), (.34,.67), (.32,.65)],
                      [n]*4, [(.68,.57,.45,1), (.84,.79,.72,1), (1,1,1,1), (.73,.69,.64,1)], 0)
    trunk = assemble(mesh, 'Split trunk')
    sites = [(Vector((x, .046*math.sin(i*4), .16)), .115+.026*math.sin(i), i*2.4)
             for i, x in enumerate((-1.15, -.99, -.79, -.68, -.14, .37, .54, .69))]
    obj = cap_mesh(trunk.data, sites, mat, f'log_{variant}' + ('_lod1' if reduced else ''), reduced)
    bpy.data.objects.remove(trunk, do_unlink=True)
    return obj


def litter(mat, variant, reduced):
    """A metre of fallen needles, curled leaves, twigs and sparse grass fans."""
    mesh = Opaque(mat)
    rng = random.Random(962)
    for i in range(8):
        root = radial(i*2.4)*(.16+.32*i/7) + UP*FOOT
        for j in range(7):
            a = rng.uniform(0, TAU)
            side = radial(a+math.pi/2)*(.019 if reduced else .009)
            reach = rng.uniform(.068, .216)
            height = rng.uniform(.12, .266)
            tip = root + radial(a)*reach + UP*(.269 if i == j == 0 else height)
            if not reduced or j < 3:
                mesh.surface((root-side, UP, (.06,.11,.015,1)),
                             (tip, UP, (.57,.71,.18,1)), (root+side, UP, (.1,.14,.02,1)))
    for i in range(4):
        root = Vector((rng.uniform(-.39,.39), rng.uniform(-.39,.39), .006))
        shoot(mesh, root, root + radial(i*2.4)*.21 + UP*.021, .011)
        mesh.uv[-9:] = [(.24,.63), (.24,.65), (.32,.64)]*3
    for i in range(132):
        p = Vector((rng.uniform(-.5,.5), rng.uniform(-.5,.5), .004))
        a = rng.uniform(0, TAU)
        axis = radial(a)*rng.uniform(.056,.146)
        side = radial(a+math.pi/2)*(.026 if i < 12 else .004)
        c = moss_color(np.array((.54, .29, .103)), rng.uniform(.36, 1.45))
        if reduced and (i % 2 or i >= 60):
            continue
        if reduced:
            side *= 2.1
        if i < 12:
            mesh.surface((p, UP, c), (p+axis*.4-side+UP*.009, UP, c),
                         (p+axis, UP, c), (p+axis*.4+side+UP*.017, UP, c))
        else:
            mesh.surface((p-side, UP, c), (p+axis+UP*.008, UP, c), (p+side, UP, c))
    return assemble(mesh, f'litter_{variant}' + ('_lod1' if reduced else ''), (1.08, 1.08, .194))


def opaque_export(obj, out, stats):
    """Point all opaque forms at the shared understory atlas."""
    path = out / (obj.name + '.glb')
    raw = path.read_bytes()
    length = struct.unpack_from('<I', raw, 12)[0]
    doc = json.loads(raw[20:20+length])
    for im in doc['images']:
        assert im['name'] in ('understory_normal', 'understory_albedo')
        im['uri'] = im['name'] + '.png'
        assert (out / im['uri']).is_file()
    payload = json.dumps(doc, separators=(',', ':')).encode()
    payload += b' ' * (-len(payload) % 4)
    tail = raw[20+length:]
    path.write_bytes(struct.pack('<5I', 0x46546C67, 2, 20+len(payload)+len(tail),
                                 len(payload), 0x4E4F534A) + payload + tail)
    prim, = doc['meshes'][0]['primitives']
    mat = doc['materials'][prim['material']]
    assert mat['name'] == ('peat_water' if obj.name.startswith('pool_') else 'rock_stone') and mat.get('alphaMode', 'OPAQUE') == 'OPAQUE'
    assert {'POSITION', 'NORMAL', 'COLOR_0', 'TEXCOORD_0'} <= prim['attributes'].keys()
    assert doc['accessors'][prim['indices']]['count'] == stats['triangles']*3
    return hashlib.sha256(path.read_bytes()).hexdigest()


def projected_cover(mesh, levels=None):
    """Projected triangle union above the duff at the two study scales, averaged over four yaws.

    Orthographic at the focus distance. For cards use the converter's mip chain, the longest
    screen derivative for LOD and repeat/trilinear sampling before alpha scissoring.
    """
    def bilinear(level, uv):
        a = levels[level][..., 3]
        p = uv * len(a) - .5
        x, y = np.floor(p).astype(int).T
        u, v = (p - np.floor(p)).T
        return sum(a[(y+j) % len(a), (x+i) % len(a)] * wx * wy
                   for i, wx in enumerate((1-u, u)) for j, wy in enumerate((1-v, v)))

    triangles = [t for t in mesh.loop_triangles if levels is None or t.material_index == 1]
    points = np.array([[mesh.vertices[i].co[:] for i in t.vertices] for t in triangles])
    uv = np.array([[mesh.uv_layers.active.data[i].uv[:] for i in t.loops] for t in triangles])
    uv[..., 1] = 1 - uv[..., 1]
    result = {}
    for distance, tilt, fov in [(30, 32, 22.6), (80, 52, 12.7)]:
        ppm = 500 / (distance * math.tan(math.radians(fov/2)))
        area = 0
        for yaw in range(4):
            right = radial(yaw*TAU/4)
            a = math.radians(tilt)
            up = UP*math.cos(a) + UP.cross(right)*math.sin(a)
            screen = points @ np.array([right[:], up[:]]).T * ppm
            screen -= np.floor(screen.min((0, 1)))
            pixels = np.zeros(tuple(np.ceil(screen.max((0, 1))).astype(int)[::-1]), bool)
            for p, tex, z in zip(screen, uv, points[..., 2]):
                edges = p[1:] - p[0]
                if abs(np.linalg.det(edges)) < 1e-8:
                    continue
                inv = np.linalg.inv(edges)
                lo, hi = np.floor(p.min(0)).astype(int), np.ceil(p.max(0)).astype(int)
                y, x = np.mgrid[lo[1]:hi[1], lo[0]:hi[0]]
                weights = (np.stack((x, y), -1) + .5 - p[0]) @ inv
                inside = ((weights >= 0).all(-1) & (weights.sum(-1) <= 1)
                          & (z[0] + weights @ (z[1:] - z[0]) > .01))
                if not inside.any():
                    continue
                if levels is None:
                    pixels[y[inside], x[inside]] = True
                    continue
                delta = tex[1:] - tex[0]
                rho = np.linalg.norm(inv @ delta, axis=1).max() * len(levels[0])
                lod = min(math.log2(max(1, rho)), len(levels)-1)
                t = tex[0] + weights[inside] @ delta
                f = lod - int(lod)
                alpha = (1-f)*bilinear(int(lod), t) + f*bilinear(math.ceil(lod), t)
                pixels[y[inside], x[inside]] |= alpha >= 255*THRESHOLD
            area += pixels.sum() / ppm**2
        result[f'{distance}m'] = round(float(area/4), 4)
    return result


def study_tiles(shot, job_path):
    root = job_path.resolve().parent
    path = shot['tiles']['json'].replace('@G@', str(root/'game')).replace('@P@', str(root))
    return json.loads(Path(path).read_text())


def build(out, forms=None):
    objects, stats = {}, {}
    mat = surface_material(out)
    for form, builder, count in [('bilberry', bilberry, 4), ('moss', hummock, 3),
                                 ('rock_moss', granite, 6), ('fern', fern, 3),
                                 ('litter', litter, 1), ('log', fallen_log, 1),
                                 ('bedrock', bedrock, 5), ('duff', duff, 2),
                                 ('sedge', sedge, 2), ('horsetail', horsetail, 2),
                                 ('lichen', lichen, 3), ('pool', pool, 2),
                                 ('cotton', cotton, 2), ('tussock', tussock, 2),
                                 *((form, herb, 2) for form in HERBS),
                                 *((form, cushion_colony, len(spec)) for form, spec in CUSHIONS.items()),
                                 *((form, dwarf_shrub, 3) for form in SHRUBS)]:
        if forms is not None and form not in forms:
            continue
        plants = form in ('bilberry', 'fern', *SHRUBS)
        if plants:
            alpha = leaf_maps(form, out)
            levels = foliage_levels(read_png(out / f'{form}_foliage.png'))
        for i in range(count):
            if form in SHRUBS:
                pair = [builder(form, out, alpha, i, reduced) for reduced in (False, True)]
            elif form in CUSHIONS or form in HERBS:
                pair = [builder(form, mat, i, reduced) for reduced in (False, True)]
            elif plants:
                pair = [builder(out, alpha, i, reduced) for reduced in (False, True)]
            elif form in ('rock_moss', 'bedrock'):
                pair = builder(mat, i)
            else:
                pair = [builder(mat, i, reduced) for reduced in (False, True)]
            for obj in pair:
                s = land.measure(obj)
                if plants:
                    s['projected_leaf_m2'] = projected_cover(obj.data, levels)
                elif form in ('bedrock', 'duff', 'sedge', 'horsetail', 'lichen', 'pool', 'cotton', 'tussock', *CUSHIONS, *HERBS):
                    s['projected_opaque_m2'] = projected_cover(obj.data)
                if form == 'bedrock':
                    lo, hi = (1.2, 1.8) if i < 2 else (.05, .25)
                    assert -.95 <= s['base_z_m'] <= -.28 and lo <= s['height_m'] <= hi, s
                else:
                    assert -.10 <= s['base_z_m'] <= -.05, (obj.name, s)
                assert min(t.area for t in obj.data.loop_triangles) > 1e-11, obj.name
                land.export_glb(obj, out)
                path = out / (obj.name + '.glb')
                s['glb_sha256'] = land.validate(path, s) if plants else opaque_export(obj, out, s)
                stats[obj.name] = s
                objects[obj.name] = obj
                obj.hide_render = True
            full, lod = (stats[obj.name]['triangles'] for obj in pair)
            lo, hi = BUDGET[form]
            assert lo <= full <= hi and .20 <= lod/full <= .35, (form, i, full, lod)
            projection = 'projected_leaf_m2' if plants else 'projected_opaque_m2'
            if projection in stats[pair[0].name]:
                near, far = (stats[obj.name][projection] for obj in pair)
                for view, area in near.items():
                    assert .94*area <= far[view] <= 1.06*area, (form, i, view, near, far)
            for key in ('width_x_m', 'width_y_m', 'height_m'):
                a, b = (stats[obj.name][key] for obj in pair)
                assert abs(a-b) < .08*a, (form, i, key, a, b)
    return objects, stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out_dir', type=Path)
    parser.add_argument('--skip-previews', action='store_true')
    parser.add_argument('--study-job', type=Path)
    parser.add_argument('--anchor', nargs=2, type=float, metavar=('X', 'Z'))
    args = parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    if args.study_job and not args.anchor:
        parser.error('--study-job requires --anchor X Z')
    started = time.perf_counter()
    out = args.out_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete(use_global=False)
    forms = None
    if args.study_job:
        forms = {p['name'].rsplit('_', 1)[0] for shot in json.loads(args.study_job.read_text())['shots']
                 for tile in study_tiles(shot, args.study_job)['tiles'] for p in tile['placements']}
    objects, stats = build(out, forms)
    metrics = dict(blender=bpy.app.version_string, models=stats,
                   script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    if not args.skip_previews:
        metrics.update(previews(objects, out, args.study_job, args.anchor))
    metrics['total_seconds'] = round(time.perf_counter()-started, 2)
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')


def scatter(objects):
    """Measure unions of rotated elliptical footprints on a 5 cm preview grid."""
    rng = random.Random(630)
    y, x = np.mgrid[-5.975:6:.05, -5.975:6:.05]
    cover = np.zeros(x.shape, bool)
    stone = cover.copy()
    placements = []

    def place(name, px, py, size):
        yaw = rng.random()*TAU
        w, d, _ = objects[name].dimensions
        u = (x-px)*math.cos(yaw) + (y-py)*math.sin(yaw)
        v = (y-py)*math.cos(yaw) - (x-px)*math.sin(yaw)
        footprint = (u/w)**2 + (v/d)**2 < (.47*size)**2
        group = stone if name.startswith('rock') else cover
        group[footprint] = True
        placements.append((name, px, py, size, yaw))

    for i, px, py in [(5, -1.35, -2.25), (0, -.62, -2.54), (2, 3.31, -.59),
                      (1, 2.98, -.97), (3, -4.5, 1.65), (4, 4.52, 4.75), (5, -.8, 3.9)]:
        place(f'rock_moss_{i}', px, py, 1.)
    # Broken sweeps skirt a winding glade, with ferns nested at the margins.
    drifts = [(-3.9,-3.6), (-1.6,-3.7), (2.1,-3.2), (4.6,-2.), (-3.3,-.4),
              (-4.2,2.7), (-2.4,4.7), (.1,2.6), (2.5,1.3), (4.5,3.8)]
    for i, (px, py) in enumerate(drifts):
        for j in range(3 if i % 3 else 1):
            place(f'fern_{rng.randrange(3)}', px + rng.uniform(-1,1),
                  py + rng.uniform(-1,1), rng.uniform(.72, 1.06))
    for _ in range(500):
        px, py = rng.choice(drifts)
        px += rng.gauss(0, 1.16)
        py += rng.gauss(0, .98)
        if max(abs(px), abs(py)) > 5.85:
            continue
        if stone[int((py+6)*20), int((px+6)*20)]:
            continue
        name = rng.choice(['bilberry_0', 'bilberry_1', 'bilberry_2', 'moss_0',
                           'moss_1', 'moss_1', 'moss_2'])
        place(name, px, py, rng.uniform(.78, 1.14))
        if (cover & ~stone).mean() > .625:
            break
    grass = ~cover & ~stone & (np.sin(x*1.25 + .8*y) + np.cos(y*1.6) > -.18)
    fractions = {k: round(float(v.mean()), 4) for k, v in
                 [('low_cover', cover & ~stone), ('rock', stone), ('grass', grass),
                  ('litter_and_wood', ~(cover | stone | grass))]}
    return placements, grass, fractions


def ground_props(grass):
    """Continue the colony edges at ankle height over a bed of duff."""
    rng = random.Random(726)
    props = []
    # Overlap the loose litter across cell boundaries. Smaller fans at the
    # edge of the cutaway keep most of the fine geometry rooted on the slab.
    for row in range(23):
        for col in range(23):
            x = (col-11)*.505 + rng.uniform(-.18,.18)
            y = (row-11)*.505 + rng.uniform(-.18,.18)
            opening = grass[int((y+6)*20), int((x+6)*20)]
            edge = 6 - max(abs(x), abs(y))
            size = min(edge*1.52, rng.uniform(.86,1.26) if opening else rng.uniform(.72,1.06))
            props.append(('litter_0', x, y, size, rng.random()*TAU))
            if opening:
                props.append(('litter_0', x-.09, y+.08, size*.89, rng.random()*TAU))
    for row in range(13):
        for col in range(13):
            x = (col-6)*.88 + rng.uniform(-.28,.28)
            y = (row-6)*.88 + rng.uniform(-.28,.28)
            opening = grass[int((y+6)*20), int((x+6)*20)]
            edge = 6 - max(abs(x), abs(y))
            if rng.random() < (.53 if opening else .94):
                size = min(edge, rng.uniform(.79,1.16))
                props.append(('bilberry_3', x, y, size, rng.random()*TAU))
            if rng.random() < .75:
                name = rng.choice(['moss_0', 'moss_0', 'moss_1', 'moss_2'])
                size = min(edge, rng.uniform(.59,1.01))
                props.append((name, x, y, size, rng.random()*TAU))
    # Run the last swath parallel to the cut face. A random rotation here
    # either leaves a bald border or scatters detached leaves into the sky.
    for side in range(4):
        angle = side*math.pi/2
        for j in range(36):
            along = (j-17.5)*.317 + rng.uniform(-.06,.06)
            size = rng.uniform(.54,.91)
            p = radial(angle)*(6-.54*size) + radial(angle+math.pi/2)*along
            props.append(('litter_0', p.x, p.y, size, angle+rng.randrange(4)*math.pi/2))
            if rng.random() < .47:
                props.append(('bilberry_3', p.x, p.y, size*.55, rng.random()*TAU))
    for x, y, dx, dy in [(-.8,-1.2,2.52,-.96), (-4.1,2.2,2.1,1.2)]:
        props.append(('log_0', x+dx/2, y+dy/2, math.hypot(dx,dy)/2.67, math.atan2(dy,dx)))
    return props


def preview_trees(directory):
    directory.mkdir(exist_ok=True)
    sources = []
    for name, builder, variants in [('birch', trees.build_birch, range(3)),
                                    ('pine', trees.build_pine, [0])]:
        alpha = trees.atlas(name, directory)
        trees.bark_texture(name, directory)
        for i in variants:
            tree, obj = builder(directory, alpha, 3, i)
            bpy.data.objects.remove(tree.reduced_obj, do_unlink=True)
            obj.hide_render = True
            sources.append(obj)
        trees.preview_cutoff(bpy.data.materials[name+'_foliage'])
    return sources


def instance(src, x, y, size, yaw):
    obj = bpy.data.objects.new('Preview_' + src.name, src.data)
    bpy.context.collection.objects.link(obj)
    obj.location = (x, y, 0)
    obj.rotation_euler.z = yaw
    obj.scale = (size,)*3
    return obj


def horizon(objects, sources, floor, placements):
    """Continue the flat study patch into an ascending treeline for the eye view."""
    def elevation(x, y):
        return .43*max(0, x-6) + .17*max(0, y-12) + .19*max(0, -x-8)

    xs, ys = [-60, -8, 6, 60], [-10, 12, 60]
    mesh = bpy.data.meshes.new('Distant slope')
    vertices = [(x, y, elevation(x,y)-.01) for y in ys for x in xs]
    mesh.from_pydata(vertices, [], [(i, i+1, i+5, i+4) for i in (0, 1, 2, 4, 5, 6)])
    mesh.materials.append(floor)
    slope = bpy.data.objects.new(mesh.name, mesh)
    bpy.context.collection.objects.link(slope)
    backdrop = [slope]
    rng = random.Random(540)
    for row in range(10):
        for col in range(-row-4, row+5):
            src = rng.choice([*sources, sources[-1], sources[-1]])
            x = 4.2*col+rng.uniform(-2,2)
            y = 9+row*4+rng.random()*3
            if (row < 3 and abs(x) < 3) or (x > 7 and rng.random() < .72):
                continue
            tree = instance(src, x, y, rng.uniform(.32, .75), rng.uniform(0, TAU))
            tree.location.z = elevation(x, y)-.09
            backdrop.append(tree)
    # Overlap the preview drifts across the slope. Fine debris survives
    # through the first belt, then only the low sprigs and cushions carry on.
    for dy in range(0, 56, 11):
        for dx in range(-dy-11, dy+12, 11):
            if not dx and not dy:
                continue
            for name, px, py, size, yaw in placements:
                x, y = px+dx, py+dy
                if y < abs(x)-7 or name == 'log_0' or max(abs(x), y) > 60:
                    continue
                if name == 'litter_0' and (max(abs(x), y) > 14 or rng.random() < .49):
                    continue
                if dy > 24 and rng.random() < .26:
                    continue
                if name.startswith('rock'):
                    size *= rng.uniform(.32, .68)
                else:
                    size *= 1.13
                obj = instance(objects[name+'_lod1'], x, y, size, yaw + rng.uniform(-1, 1))
                obj.location.z = elevation(x, y)-.011
                normal = Vector((-.43 if x > 6 else (.19 if x < -8 else 0),
                                 -.17 if y > 12 else 0, 1)).normalized()
                obj.rotation_euler.rotate(UP.rotation_difference(normal))
                backdrop.append(obj)
    return backdrop


def sheet(directory, names, cols, filename, factor):
    tiles = []
    for name in names:
        im = bpy.data.images.load(str(directory / (name+'.png')), check_existing=False)
        im.colorspace_settings.name = 'Non-Color'
        w, h = im.size
        data = np.empty(h*w*4, np.float32)
        im.pixels.foreach_get(data)
        tiles.append(data.reshape(h//factor, factor, w//factor, factor, 4).mean(axis=(1,3)))
        bpy.data.images.remove(im)
    rows = [np.hstack(tiles[i:i+cols]) for i in range(0, len(tiles), cols)]
    trees.png(directory / filename, np.vstack(rows[::-1]))


def study_placements(data, anchor):
    """Replay the stamper's signed 64-bit hash and turns on a flat, fully stocked stand."""
    m = data['tile_m']
    ax, az = anchor
    for tx in range(math.floor(ax/m)-2, math.floor(ax/m)+3):
        for tz in range(math.floor(az/m)-2, math.floor(az/m)+2):
            h = (tx*73856093) ^ (tz*19349663)
            h = ((h ^ (h >> 13))*1274126177 + 2**63) % 2**64 - 2**63
            h = abs(h ^ (h >> 16))
            turn = (h >> 4) % 4 * math.pi/2
            for p in data['tiles'][h % len(data['tiles'])]['placements']:
                x, y, yaw = p['x'], p['y'], p['yaw']
                if h & 64:
                    x, yaw = -x, math.pi-yaw
                px = (tx+.5)*m - ax + x*math.cos(turn) - y*math.sin(turn)
                py = az - (tz+.5)*m + y*math.cos(turn) + x*math.sin(turn)
                if abs(px) < 22 and -15 < py < 20:
                    yield p['name'], px, py, p['size'], yaw+turn


def previews(objects, out, job_path, anchor):
    directory = out / 'previews'
    directory.mkdir(exist_ok=True)
    for mat in bpy.data.materials:
        if mat.name.endswith('_foliage'):
            trees.preview_cutoff(mat)
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.device = 'CPU'
    scene.cycles.samples = 10
    scene.cycles.seed = 412
    scene.cycles.use_denoising = True
    scene.cycles.transparent_max_bounces = 32
    scene.cycles.max_bounces = 2
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = 'PNG'
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.look = 'AgX - Medium High Contrast'
    bg = scene.world.node_tree.nodes.get('Background')
    bg.inputs[0].default_value = (.61, .76, .98, 1)
    bg.inputs[1].default_value = .65
    light = bpy.data.lights.new('Sun', 'SUN')
    light.energy, light.angle = 4., math.radians(3)
    sun = bpy.data.objects.new('Sun', light)
    scene.collection.objects.link(sun)
    sun.location = (16, -5, 14)
    trees.aim(sun, (0, 0, 0))
    # Warm brown duff under the loose needles and leaves.
    floor = land.simple_material('Forest litter', (.09, .084, .048))
    nodes, links = floor.node_tree.nodes, floor.node_tree.links
    noise = nodes.new('ShaderNodeTexNoise')
    noise.inputs['Scale'].default_value = 21
    noise.inputs['Detail'].default_value = 6
    noise.inputs['Roughness'].default_value = .76
    links.new(nodes.new('ShaderNodeNewGeometry').outputs['Position'], noise.inputs['Vector'])
    ramp = nodes.new('ShaderNodeValToRGB')
    ramp.color_ramp.elements[0].color = (.026, .012, .006, 1)
    ramp.color_ramp.elements[1].color = (.123, .067, .031, 1)
    ramp.color_ramp.elements[0].position = .35
    ramp.color_ramp.elements[1].position = .65
    links.new(noise.outputs['Fac'], ramp.inputs[0])
    links.new(ramp.outputs[0], nodes.get('Principled BSDF').inputs['Base Color'])
    ground = land.box('Ground', (0, 0, -.05), (120, 120, .10), floor)
    cam = bpy.data.objects.new('Camera', bpy.data.cameras.new('Camera'))
    scene.collection.objects.link(cam)
    scene.camera = cam
    times = {}

    def render(name, location, target, lens, w=1440, h=800):
        cam.location = location
        trees.aim(cam, target)
        cam.data.lens = lens
        scene.render.resolution_x, scene.render.resolution_y = w, h
        path = directory / (name + '.png')
        scene.render.filepath = str(path)
        start = time.perf_counter()
        bpy.ops.render.render(write_still=True)
        land.strip_png_metadata(path)
        times[name] = round(time.perf_counter()-start, 3)

    if job_path:
        job = json.loads(job_path.read_text())
        w, h = job['size']
        for shot in job['shots']:
            plants = []
            ex, ey, _ = shot['views'][0]['patch_eye']
            for name, x, y, size, yaw in study_placements(study_tiles(shot, job_path), anchor):
                if math.hypot(x-ex, y-ey) >= shot['tiles']['near']:
                    name += '_lod1'
                plants.append(instance(objects[name], x, y, size, yaw))
            for view in shot['views']:
                # The game's FOV is vertical, Blender's sensor fit is horizontal.
                lens = cam.data.sensor_width*h/w / (2*math.tan(math.radians(view['fov']/2)))
                render(view['name'], view['patch_eye'], view['patch_target'], lens, w, h)
            for obj in plants:
                obj.hide_render = True
        sheet(directory, list(times), len(times), 'side_by_side.png', 2)
        return dict(render_seconds=times, anchor=anchor)

    solos = []
    for name, obj in objects.items():
        if name.endswith('_lod1'):
            continue
        obj.hide_render = False
        size = max(obj.dimensions)
        target = UP * (obj.dimensions.z + FOOT)*.45
        render(name+'_eye', target + Vector((.9, -2., .91))*size, target, 68, 576, 576)
        solos.append(name+'_eye')
        obj.hide_render = True
    sheet(directory, solos, 3, 'contact.png', 2)
    sources = preview_trees(directory / 'canopy')
    for src, (x, y, yaw) in zip(sources, [(-3.65,-.94,.7), (1.75,-.10,.35),
                                          (-2.46,4.6,1.2), (4.85,2.13,.65)]):
        instance(src, x, y, .83, yaw)
    placements, grass, fractions = scatter(objects)
    placements.extend(ground_props(grass))
    plants = [instance(objects[name], x, y, size, yaw) for name, x, y, size, yaw in placements]
    backdrop = horizon(objects, sources, floor, placements)
    render('patch_eye', (0, -6.0, 1.70), (0, 1.5, 1.26), 17, 1800, 1000)
    ground.scale = (12, 12, .10)
    for obj in backdrop:
        obj.hide_render = True
    for obj, (name, *_) in zip(plants, placements):
        obj.data = objects[name+'_lod1'].data
    for distance, angle, lens in [(30, 32, 50), (80, 52, 90)]:
        a = math.radians(angle)
        render(f'patch_{distance}m', (0, -distance*math.cos(a), distance*math.sin(a)),
               (0, 0, .5), lens, 1800, 1000)
    sheet(directory, ['patch_eye', 'patch_30m', 'patch_80m'], 3, 'side_by_side.png', 2)
    # Keep the original drift estimates separate from the overlapping infill.
    triangles = {name: len(obj.data.loop_triangles) for name, obj in objects.items()}
    cost = {level: sum(triangles[name+suffix] for name, *_ in placements)
            for level, suffix in [('full', ''), ('reduced', '_lod1')]}
    return dict(render_seconds=times, primary_drift_footprints=fractions,
                patch_instances=len(plants), patch_understory_triangles=cost)


if __name__ == '__main__':
    main()
