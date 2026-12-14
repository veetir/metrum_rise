# SPDX-License-Identifier: GPL-3.0-or-later

"""Seamless forest-floor tiles from the study patch's composition rules.

The mesic set uses the study patch's colonies and glades. The rocky and dry heath sets
share low shrub and lichen bands, with exposed stone measured from the converted meshes.
Dry heath (site 2) occupies even tiles and the sandier esker (site 9) odd tiles. Spruce
and pine mire (sites 4 and 5) follow raised banks around dark peat channels.
Herb-rich (site 1) and lakeshore (site 7) alternate tall drifts with lower openings. Coordinates are Blender's
x east, y north in metres from the centre of a 12 m square, wrapping at its edges.

blender -b --factory-startup --python tools/understory_tiles.py -- <out.json> [--set mesic|rocky|dry_heath|spruce_mire|pine_mire|herb_rich|lakeshore]

Blender only for its numpy; reads the model footprints from the converted GLBs.
"""
import argparse
from functools import cache
import json
import math
from pathlib import Path
import random
import struct
import sys

import numpy as np

TAU = 2*math.pi
TILE_M = 12.0
GRID_M = .05
CELLS = int(TILE_M/GRID_M)
MODELS = Path(__file__).resolve().parent.parent / 'godot/assets/models/vegetation/understory'
# The study patch's measured cover of bilberry and moss, which its colonies grow to.
COVER = .625


@cache
def model(name):
    data = (MODELS / f'{name}.glb').read_bytes()
    length, = struct.unpack_from('<I', data, 12)
    return json.loads(data[20:20+length]), data[28+length:]


@cache
def triangles(name):
    gltf, _ = model(name)
    return sum(gltf['accessors'][prim['indices']]['count']//3
               for mesh in gltf['meshes'] for prim in mesh['primitives'])


def stamp_stone(mask, name, px, py, size, yaw):
    """Rasterise the union above the 1 cm duff sheet, including the raised islands."""
    gltf, data = model(name)
    prim, = gltf['meshes'][0]['primitives']

    def values(index, width):
        acc = gltf['accessors'][index]
        view = gltf['bufferViews'][acc['bufferView']]
        fmt = np.dtype({5123: '<u2', 5125: '<u4', 5126: '<f4'}[acc['componentType']])
        offset = view.get('byteOffset', 0) + acc.get('byteOffset', 0)
        return np.ndarray((acc['count'], width), fmt, data, offset,
                          (view.get('byteStride', width*fmt.itemsize), fmt.itemsize))

    x, z, south = values(prim['attributes']['POSITION'], 3).T * size
    c, s = math.cos(yaw), math.sin(yaw)
    plane = np.stack((px+x*c+south*s, py+x*s-south*c), axis=1)/GRID_M + CELLS/2
    for indices in values(prim['indices'], 1).reshape(-1, 3):
        p, h = plane[indices], z[indices]
        edges = p[1:] - p[0]
        if h.max() <= .01 or abs(np.linalg.det(edges)) < 1e-8:
            continue
        lo, hi = np.floor(p.min(0)).astype(int), np.ceil(p.max(0)).astype(int)
        row, col = np.mgrid[lo[1]:hi[1], lo[0]:hi[0]]
        w = (np.stack((col, row), -1) + .5 - p[0]) @ np.linalg.inv(edges)
        inside = ((w >= 0).all(-1) & (w.sum(-1) <= 1) & (h[0]+w@(h[1:]-h[0]) > .01))
        mask[row[inside] % CELLS, col[inside] % CELLS] = True


@cache
def footprint(name):
    """Plan dimensions from the glTF bounds. World north is glTF -Z."""
    gltf, _ = model(name)
    low, high = [math.inf]*3, [-math.inf]*3
    for mesh in gltf['meshes']:
        for primitive in mesh['primitives']:
            accessor = gltf['accessors'][primitive['attributes']['POSITION']]
            low = [min(a, b) for a, b in zip(low, accessor['min'])]
            high = [max(a, b) for a, b in zip(high, accessor['max'])]
    return high[0]-low[0], high[2]-low[2]


def wrap(v):
    return (v + TILE_M/2) % TILE_M - TILE_M/2


# (variant, x, y, scale, yaw). The plucked faces occupy two interiors.
# Shorter, offset slabs follow the local strike through gaps in the heath.
OUTCROPS = [
    [(1, -1.7, .4, 1., -.48), (3, 2.8, 1.5, 1., -.27), (4, .8, -3.4, 1., -.55)],
    [(2, 1., 1.9, 1., .49), (3, -2.6, -.78, 1., .25), (4, .4, -3., .91, .64),
     (4, 3.8, -1.48, .85, .27)],
    [(0, .8, -1.7, 1., 1.28), (4, -2.75, 1.1, 1., 1.52), (4, 2.8, 2.3, .92, 1.12)],
    [(2, -2.2, -.8, .91, 1.87), (3, 1., 2.4, 1.04, 2.07), (3, 2.6, -2., .9, 1.96),
     (4, -3.4, 3.31, .87, 2.4)],
]


def heath(rng, index, rocky, place, stone, cell):
    # The sandier esker tiles have scattered till and wider exposed needle beds.
    esker = not rocky and index % 2 == 1
    lichen_threshold = 1.14 if rocky else .98 if esker else .67
    if rocky:
        for i, *pose in OUTCROPS[index % len(OUTCROPS)]:
            place(f'bedrock_{i}', *pose)
    elif esker:
        for _ in range(6):
            x, y = rng.uniform(-6, 6), rng.uniform(-6, 6)
            for i in range(4):
                size = rng.uniform(.26, .38) if not i else rng.uniform(.077, .18)
                place(f'rock_moss_{rng.randrange(6)}', x+rng.gauss(0, .64), y+rng.gauss(0, .54), size)
        place('log_0', x+1, y, .72)
    # Intersect two periodic swells to form winding lichen colonies. Heather
    # follows the drier shoulders, with dark crowberry islands between them.
    a, b, c = [rng.random()*TAU for _ in range(3)]

    def bands(x, y):
        u, v = TAU*x/TILE_M, TAU*y/TILE_M
        return (math.sin(2*u+v+a) + .8*math.cos(3*v+b+math.sin(2*u)) + .4*math.sin(5*u-3*v),
                math.cos(u-2*v+c) + .55*math.sin(3*u+3*v+b))

    for x, y in lattice(rng, 28 if rocky else 26, .18):
        if not stone[cell(x, y)]:
            place('duff_0', x, y, rng.uniform(.56, 1.14) * (1.09 if esker else 1))
    for x, y in lattice(rng, 24 if rocky else 22, .25):
        if stone[cell(x, y)]:
            continue
        drift, dry = bands(x, y)
        if drift > lichen_threshold:
            name = f'lichen_{rng.randrange(3)}'
        elif dry > .88:
            name = f'heather_{rng.randrange(3)}'
        elif dry < -.63:
            name = f'crowberry_{rng.randrange(3)}'
        elif drift < -.35:
            name = f'lingonberry_{rng.randrange(3)}'
        else:
            name = f'drymoss_{rng.randrange(2)}'
        size = rng.uniform(.48, 1.07) * (.77 if esker else 1)
        if not rocky and name.startswith('heather'):
            size = min(1.02, max(.66, size))
        if not rocky and name.startswith('lichen'):
            size = min(1., .57+.43*size)
        place(name, x, y, size)
        if rng.random() < .18:
            place(f'drymoss_{rng.randrange(2)}', x+.19, y-.16, rng.uniform(.42, .81))


def mire(rng, index, place, pine):
    # A sinuous channel, with horsetails just inside its banks and a skirt
    # of sedges outside. Only the raised shoulders support dwarf shrubs.
    a, b = rng.random()*TAU, rng.random()*TAU
    for x, y in lattice(rng, 22 if pine else 23, .18):
        place('duff_1', x, y, rng.uniform(.72, 1.16))
    pools = []
    for x, y in lattice(rng, 22 if pine else 21, .24):
        u, v = TAU*x/TILE_M, TAU*y/TILE_M
        bank = (math.sin(2*u+v+a+.8*math.sin(2*v+b)) + .61*math.cos(3*v-u+b)
                + .23*math.sin(5*u+4*v))
        # Keep individual pools apart, even across a wrap. Fewer open
        # channels in pine mire, with cotton grass on low, saturated lawns.
        if bank < (-1.24 if pine else -.73):
            if bank < -1.05 and all(math.hypot(wrap(x-px), wrap(y-py)) > 1.38 for px, py in pools):
                place(f'pool_{rng.randrange(2)}', x, y, rng.uniform(.93, 1.15))
                pools.append((x, y))
            elif not pine and bank > -1.16 and rng.random() < .83:
                place(f'horsetail_{rng.randrange(2)}', x, y, rng.uniform(.83, 1.08))
            continue
        if pine:
            drift = math.sin(3*u-v+b) + math.cos(2*v+a)
            if bank < .28:
                place('sphagnum_4' if drift > -.74 else 'sphagnum_3', x, y, rng.uniform(.62, .94))
                if rng.random() < .48:
                    form = 'cotton' if drift > .21 else 'sedge'
                    place(f'{form}_{rng.randrange(2)}', x, y, rng.uniform(.77, 1.16))
            else:
                i = 2 if drift > 1.36 else int(bank > .97)
                place(f'sphagnum_{i}', x, y, rng.uniform(.59, .87))
                if rng.random() < .84:
                    form = ('labrador' if drift > .94 else 'heather' if drift > .02
                            else 'bogberry' if drift > -.96 else 'crowberry')
                    place(f'{form}_{rng.randrange(3)}', x+.19, y-.16, rng.uniform(.85, 1.02))
            continue
        if bank < -.22:
            place('sphagnum_3', x, y, rng.uniform(.43, .76))
            if rng.random() < .77:
                place(f'sedge_{rng.randrange(2)}', x, y, rng.uniform(.57, 1.09))
        else:
            rust = math.sin(3*u-v+b) + math.cos(2*v+a) > 1.18
            i = 2 if rust else int(bank > .58)
            place(f'sphagnum_{i}', x, y, rng.uniform(.61, .98))
            if rng.random() < .51:
                name = f'bogberry_{rng.randrange(3)}' if i == 1 else f'bilberry_{rng.randrange(3)}'
                place(name, x+.137, y-.122, rng.uniform(.76, 1.03))
            if rng.random() < .39:
                place('sphagnum_3', x-.26, y+.21, rng.uniform(.54, .82))
    if pine:
        if index % 4 == 1:
            place('log_0', 1.1, -2.7, .87)
        return
    for j in range(3+index%2):
        place('log_0', rng.uniform(-4, 4), (j-1)*2.65+rng.uniform(-.72, .72),
              rng.uniform(1.11, 1.58), rng.uniform(-1., 1.))


def grove(rng, place):
    # Low carpets spill between the taller banks of fern and cranesbill.
    a, b = rng.random()*TAU, rng.random()*TAU
    for x, y in lattice(rng, 22, .21):
        place('litter_0', x, y, rng.uniform(.72, 1.14))
    for x, y in lattice(rng, 22, .24):
        u, v = TAU*x/TILE_M, TAU*y/TILE_M
        bank = math.sin(2*u+v+a) + .67*math.cos(3*v-u+b) + .33*math.sin(5*u+4*v)
        drift = math.sin(u-2*v+b) + .51*math.cos(4*u+v+a)
        if bank > .82:
            place(f'fern_{rng.choice((1, 2, 2))}', x, y, rng.uniform(.99, 1.16))
        elif bank < -1.17:
            place(f'tussock_{rng.randrange(2)}', x, y, rng.uniform(.41, .67))
        else:
            form = ('cranesbill' if drift > .72 else 'valleylily' if drift > -.11
                    else 'anemone' if drift > -.76 else 'maylily')
            place(f'{form}_{rng.randrange(2)}', x, y, rng.uniform(.93, 1.32))
        if rng.random() < .41:
            if bank > .17 and drift < .43:
                name = f'fern_{rng.randrange(3)}'
            elif bank < -.65:
                name = 'moss_0'
            else:
                name = f'sedge_{rng.randrange(2)}'
            place(name, x+.23, y-.21, rng.uniform(.74, 1.13))


def shore(rng, place, stone, cell):
    # The biome already bounds the 16 m band. Local swales run through
    # tussocks, interrupted by drift stone and islands of taller scrub.
    a, b = rng.random()*TAU, rng.random()*TAU
    for _ in range(4):
        x, y = rng.uniform(-6, 6), rng.uniform(-6, 6)
        for i in range(3):
            place(f'rock_moss_{rng.randrange(6)}', x+rng.gauss(0, .35), y+rng.gauss(0, .31),
                  rng.uniform(.31, .55) if i == 0 else rng.uniform(.092, .19))
    for x, y in lattice(rng, 21, .22):
        place('duff_1', x, y, rng.uniform(.61, 1.07))
    for x, y in lattice(rng, 23, .23):
        if stone[cell(x, y)]:
            continue
        u, v = TAU*x/TILE_M, TAU*y/TILE_M
        bank = math.cos(2*u-v+a+.75*math.sin(3*v)) + .66*math.sin(3*v+u+b)
        drift = math.sin(2*v+u+b) + .48*math.cos(3*u+2*v+a)
        if bank > 1.14:
            name = f'willow_{rng.randrange(3)}' if drift > .63 else f'gale_{rng.randrange(3)}'
        elif bank > .35 and drift < -.35:
            name = f'meadowsweet_{rng.randrange(2)}'
        elif bank > -.47:
            name = f'tussock_{rng.randrange(2)}'
        else:
            name = f'sedge_{rng.randrange(2)}'
        place(name, x, y, rng.uniform(.71, 1.06))
        if rng.random() < .49:
            place('sphagnum_3' if bank < .56 else 'moss_0', x-.175, y+.16, rng.uniform(.47, .83))


def lattice(rng, n, jitter):
    mid = (n-1)*.5
    for row in range(n):
        for col in range(n):
            yield ((col-mid)*TILE_M/n + rng.uniform(-jitter, jitter),
                   (row-mid)*TILE_M/n + rng.uniform(-jitter, jitter))


def tile(seed, habitat):
    rng = random.Random(seed)
    centres = (np.arange(CELLS) + .5)*GRID_M - TILE_M/2
    y, x = np.meshgrid(centres, centres, indexing='ij')
    cover = np.zeros(x.shape, bool)
    stone = cover.copy()
    placements = []

    def cell(px, py):
        return int((wrap(py) + TILE_M/2)/GRID_M) % CELLS, int((wrap(px) + TILE_M/2)/GRID_M) % CELLS

    def place(name, px, py, size, yaw=None):
        yaw = rng.random()*TAU if yaw is None else yaw
        px, py = wrap(px), wrap(py)
        if habitat != 'mesic' and name.startswith(('bedrock', 'rock_moss')):
            stamp_stone(stone, name, px, py, size, yaw)
        elif name not in ('duff_0', 'duff_1', 'litter_0', 'log_0', 'pool_0', 'pool_1'):
            w, d = footprint(name)
            # Nearest-image offsets, so a footprint crossing an edge marks the far side too.
            dx, dy = wrap(x-px), wrap(y-py)
            u = dx*math.cos(yaw) + dy*math.sin(yaw)
            v = dy*math.cos(yaw) - dx*math.sin(yaw)
            group = stone if name.startswith(('rock', 'bedrock')) else cover
            group[(u/w)**2 + (v/d)**2 < (.47*size)**2] = True
        # Rounding an edge placement can land exactly on the next tile.
        px, py = round(px, 3), round(py, 3)
        placements.append((name, px if px < TILE_M/2 else -TILE_M/2,
                           py if py < TILE_M/2 else -TILE_M/2, round(size, 3), round(yaw, 4)))

    if habitat != 'mesic':
        if habitat == 'herb_rich':
            grove(rng, place)
        elif habitat == 'lakeshore':
            shore(rng, place, stone, cell)
        elif habitat in ('spruce_mire', 'pine_mire'):
            mire(rng, seed-1000, place, habitat == 'pine_mire')
        else:
            heath(rng, seed-1000, habitat == 'rocky', place, stone, cell)
        return placements, dict(rock=round(float(stone.mean()), 4),
                                low_cover=round(float((cover & ~stone).mean()), 4))

    for _ in range(rng.choice([0, 1, 1, 2, 2, 3])):
        place(f'rock_moss_{rng.randrange(6)}', rng.uniform(-6, 6), rng.uniform(-6, 6),
              rng.uniform(.8, 1.1))
    # Drift centres at least 2.6 m apart (wrapped), so the colonies leave glades between them.
    drifts = []
    while len(drifts) < 10:
        for _ in range(200):
            p = (rng.uniform(-6, 6), rng.uniform(-6, 6))
            if all(math.hypot(wrap(p[0]-q[0]), wrap(p[1]-q[1])) > 2.6 for q in drifts):
                break
        else:
            break
        drifts.append(p)
    for i, (px, py) in enumerate(drifts):
        for _ in range(3 if i % 3 else 1):
            place(f'fern_{rng.randrange(3)}', px + rng.uniform(-1, 1), py + rng.uniform(-1, 1),
                  rng.uniform(.72, 1.06))
    for _ in range(800):
        px, py = rng.choice(drifts)
        px, py = px + rng.gauss(0, 1.16), py + rng.gauss(0, .98)
        if stone[cell(px, py)]:
            continue
        name = rng.choice(['bilberry_0', 'bilberry_1', 'bilberry_2', 'moss_0', 'moss_1',
                           'moss_1', 'moss_2'])
        place(name, px, py, rng.uniform(.78, 1.14))
        if (cover & ~stone).mean() > COVER:
            break
    # The study patch's grass openings, at whole wave numbers across the tile so they wrap.
    phase = rng.uniform(0, TAU), rng.uniform(0, TAU)
    k = TAU/TILE_M
    grass = ~cover & ~stone & (np.sin(k*(2*x + y) + phase[0]) + np.cos(k*3*y + phase[1]) > -.18)
    fractions = {name: round(float(mask.mean()), 4) for name, mask in
                 [('low_cover', cover & ~stone), ('rock', stone), ('grass', grass),
                  ('litter_and_wood', ~(cover | stone | grass))]}
    # The litter bed and the bilberry/moss lattice, at spacings that divide the tile.
    for px, py in lattice(rng, 24, .18):
        opening = grass[cell(px, py)]
        size = rng.uniform(.86, 1.26) if opening else rng.uniform(.72, 1.06)
        place('litter_0', px, py, size)
        if opening:
            place('litter_0', px-.09, py+.08, size*.89)
    for px, py in lattice(rng, 14, .28):
        if rng.random() < (.53 if grass[cell(px, py)] else .94):
            place('bilberry_3', px, py, rng.uniform(.79, 1.16))
        if rng.random() < .75:
            place(rng.choice(['moss_0', 'moss_0', 'moss_1', 'moss_2']), px, py,
                  rng.uniform(.59, 1.01))
    if rng.random() < .4:
        place('log_0', rng.uniform(-6, 6), rng.uniform(-6, 6), rng.uniform(.8, 1.0))
    return placements, fractions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--tiles', type=int, default=4)
    parser.add_argument('--set', choices=['mesic', 'rocky', 'dry_heath', 'spruce_mire',
                                         'pine_mire', 'herb_rich', 'lakeshore'], default='mesic')
    args = parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    tiles = []
    for seed in range(args.tiles):
        placements, fractions = tile(1000 + seed, args.set)
        tiles.append(dict(fractions=fractions, placements=[
            dict(name=n, x=x, y=y, size=s, yaw=yaw) for n, x, y, s, yaw in placements]))
        costs = [sum(triangles(name+suffix) for name, *_ in placements) for suffix in ('', '_lod1')]
        print('TILE', seed, len(placements), costs, fractions)
        if args.set != 'mesic':
            assert 1100 <= len(placements) <= 1300 and costs[0] <= 350000
        if args.set == 'rocky':
            assert .12 <= fractions['rock'] <= .18
    args.out.write_text(json.dumps(dict(blender_xy_up_z=True, tile_m=TILE_M, tiles=tiles)))


main()
