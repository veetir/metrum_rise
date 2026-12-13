# SPDX-License-Identifier: GPL-3.0-or-later

"""Seamless forest-floor tiles from the study patch's composition rules.

The study patch (tools/model_understory.py, scatter and ground_props) is one 12 m square with a
cut face. These tiles keep its rules (rocks first, fern drifts skirting glades, bilberry and moss
colonies grown around the drifts to the same cover, a litter bed and a bilberry/moss lattice under
everything) but wrap every footprint and every opening around the tile's edges, so any tile sits
beside any other, rotated or mirrored, without a seam. Plane coordinates are Blender's: x east,
y north, in metres from the tile centre.

blender -b --factory-startup --python tools/understory_tiles.py -- <out.json> [--set mesic|rocky]

Blender only for its numpy; reads the model footprints from the converted GLBs.
"""
import argparse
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


def footprint(name):
    """Width along x and depth along y of a model, from its GLB's position bounds (glTF is Y up,
    so the plane's y is glTF's -z)."""
    data = (MODELS / f'{name}.glb').read_bytes()
    length, = struct.unpack_from('<I', data, 12)
    gltf = json.loads(data[20:20+length])
    low, high = [math.inf]*3, [-math.inf]*3
    for mesh in gltf['meshes']:
        for primitive in mesh['primitives']:
            accessor = gltf['accessors'][primitive['attributes']['POSITION']]
            low = [min(a, b) for a, b in zip(low, accessor['min'])]
            high = [max(a, b) for a, b in zip(high, accessor['max'])]
    return high[0]-low[0], high[2]-low[2]


def wrap(v):
    return (v + TILE_M/2) % TILE_M - TILE_M/2


def tile(seed, sizes, rocky):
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
        w, d = sizes[name]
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

    if rocky:
        # Parallel scoured backs with shorter shelves breaking through the soil
        # beside them. Keep the principal slab near the interior so a neighbour's
        # independent quarter-turn cannot bisect it with another large slab.
        flow = rng.uniform(0, TAU)
        cx, cy = rng.uniform(-1.6, 1.6), rng.uniform(-1.6, 1.6)
        shelves = [
            [(0, 0, 0), (1, -1.5, 3.1), (2, 2.8, 2.6), (2, 1.7, -3.4)],
            [(0, 0, 0), (1, 3.8, 1.8), (2, -3.6, -1.8), (2, -4.1, -4.3)],
            [(0, 0, 0), (1, -1.6, 2.3), (2, 2.5, 3.4), (2, -3.9, -.8)],
            [(1, 0, 0), (1, 3.8, -2.3), (2, -1.9, 3.7), (2, -3.9, 2.1), (2, .2, -4.2)],
        ]
        for variant, along, across in shelves[seed % len(shelves)]:
            px = cx + along*math.cos(flow) - across*math.sin(flow)
            py = cy + along*math.sin(flow) + across*math.cos(flow)
            place(f'bedrock_{variant}', px, py, rng.uniform(.87, 1.07),
                  flow + rng.uniform(-.26, .26))
    else:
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
    if not rocky:
        for i, (px, py) in enumerate(drifts):
            for _ in range(3 if i % 3 else 1):
                place(f'fern_{rng.randrange(3)}', px + rng.uniform(-1, 1), py + rng.uniform(-1, 1),
                      rng.uniform(.72, 1.06))
    target = .34 if rocky else COVER
    for _ in range(800):
        px, py = rng.choice(drifts)
        px, py = px + rng.gauss(0, 1.16), py + rng.gauss(0, .98)
        if stone[cell(px, py)]:
            continue
        if rocky:
            name = rng.choice(['bilberry_0', 'moss_0', 'moss_1', 'moss_2'])
            place(name, px, py, rng.uniform(.52, .87))
        else:
            name = rng.choice(['bilberry_0', 'bilberry_1', 'bilberry_2', 'moss_0', 'moss_1',
                               'moss_1', 'moss_2'])
            place(name, px, py, rng.uniform(.78, 1.14))
        if (cover & ~stone).mean() > target:
            break
    # The study patch's grass openings, at whole wave numbers across the tile so they wrap.
    phase = rng.uniform(0, TAU), rng.uniform(0, TAU)
    k = TAU/TILE_M
    grass = ~cover & ~stone & (np.sin(k*(2*x + y) + phase[0]) + np.cos(k*3*y + phase[1]) > -.18)
    fractions = {name: round(float(mask.mean()), 4) for name, mask in
                 [('low_cover', cover & ~stone), ('rock', stone), ('grass', grass),
                  ('litter_and_wood', ~(cover | stone | grass))]}
    # The litter bed and the bilberry/moss lattice, at spacings that divide the tile.
    def lattice(n, jitter):
        mid = (n-1)*.5
        for row in range(n):
            for col in range(n):
                px = (col-mid)*TILE_M/n + rng.uniform(-jitter, jitter)
                py = (row-mid)*TILE_M/n + rng.uniform(-jitter, jitter)
                if not rocky or not stone[cell(px, py)]:
                    yield px, py, grass[cell(px, py)]

    # Openings take two fans. Match the mesic litter count on exposed soil
    # without spending instances underneath the larger outcrops.
    litter_rows = round(math.sqrt(690 / (1 - stone.mean() + grass.mean()))) if rocky else 24
    for px, py, opening in lattice(litter_rows, .18):
        size = rng.uniform(.86, 1.26) if opening else rng.uniform(.72, 1.06)
        place('litter_0', px, py, size)
        if opening:
            place('litter_0', px-.09, py+.08, size*.89)
    for px, py, opening in lattice(17 if rocky else 14, .28):
        pick = rng.random()
        if pick < (.53 if opening else .94):
            name = 'moss_2' if rocky and pick < .26 else 'bilberry_3'
            place(name, px, py, rng.uniform(.46, .74) if rocky else rng.uniform(.79, 1.16))
        if rng.random() < .75:
            place(rng.choice(['moss_0', 'moss_0', 'moss_1', 'moss_2']), px, py,
                  rng.uniform(.45, .85) if rocky else rng.uniform(.59, 1.01))
    if not rocky and rng.random() < .4:
        place('log_0', rng.uniform(-6, 6), rng.uniform(-6, 6), rng.uniform(.8, 1.0))
    return placements, fractions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--tiles', type=int, default=4)
    parser.add_argument('--set', choices=['mesic', 'rocky'], default='mesic')
    args = parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    names = ([f'bilberry_{i}' for i in range(4)] + [f'moss_{i}' for i in range(3)]
             + [f'rock_moss_{i}' for i in range(6)] + [f'fern_{i}' for i in range(3)]
             + ['litter_0', 'log_0'])
    if args.set == 'rocky':
        names.extend(f'bedrock_{i}' for i in range(3))
    sizes = {name: footprint(name) for name in names}
    tiles = []
    for seed in range(args.tiles):
        placements, fractions = tile(1000 + seed, sizes, args.set == 'rocky')
        tiles.append(dict(fractions=fractions, placements=[
            dict(name=n, x=x, y=y, size=s, yaw=yaw) for n, x, y, s, yaw in placements]))
        print('TILE', seed, len(placements), fractions)
    args.out.write_text(json.dumps(dict(blender_xy_up_z=True, tile_m=TILE_M, tiles=tiles)))


main()
