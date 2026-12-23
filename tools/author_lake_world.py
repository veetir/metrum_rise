#!/usr/bin/env python3
"""
Write the hand-authored lake world `godot/bootstrap/worlds/<name>.sqlite`.

An invented landscape, no surveyed data: a lake with a sandy beach beside the town site, a river in
from the north and out to the south-east, low forested moraine hills in the north, a granite knoll
in the east, and one main road in from the west. The shapes below are the map's source; edit them
and run the script again. World X is east, Z is south, metres from the centre. The output is
deterministic: the same numpy and scipy give the same bytes.

The file is a `WorldDefinition` of format 8 (`rust/src/simulation/world_definition.rs`), which is
the first with `world_starting_roads`. Needs numpy and scipy. `--preview FILE.npz` also writes the
grids, for drawing the map outside the game.
"""

from __future__ import annotations

import argparse
import json
import sqlite3
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree

REPO_ROOT = Path(__file__).resolve().parents[1]
FORMAT_VERSION = 8
SIDE = 2048.0
CELL = 4.0
CHUNK_M = 512.0
N = int(SIDE / CELL) + 1
AXIS = np.linspace(-SIDE / 2, SIDE / 2, N)
X, Z = np.meshgrid(AXIS, AXIS)

# Class ids, `rust/src/simulation/biome.rs`. A beach counts only as brush-painted.
MESIC, HERB, ROCKY, OPEN_MIRE, MEADOW, WATER = 0, 1, 3, 6, 8, 11
BEACH = 14 | 0x40

LAKE_LEVEL = 80.0
POND_LEVEL = 85.0
TOWN = (-70.0, 60.0)

# Centre lines as (x, z, width).
RIVER_IN = [
    (-150, -1090, 26), (-205, -930, 24), (-150, -780, 26), (-200, -640, 30), (-130, -500, 24),
    (-20, -400, 20), (45, -290, 17), (70, -190, 22), (165, -90, 26), (205, 20, 28), (290, 110, 40),
    (340, 190, 60),
]
RIVER_OUT = [
    (690, 430, 60), (770, 480, 34), (835, 580, 26), (900, 640, 24), (950, 740, 26), (1090, 800, 30),
]
# The lake's shore, clockwise from the river mouth: points and bays, with the beach a shallow
# crescent on the west side.
LAKE = [
    (300, 125), (362, 158), (405, 128), (452, 112), (498, 58), (566, 38), (628, 72), (634, 128),
    (604, 168), (612, 214), (668, 236), (742, 228), (806, 270), (822, 336), (784, 392), (716, 424),
    (676, 470), (690, 540), (664, 612), (596, 640), (530, 628), (478, 588), (462, 536), (418, 498),
    (392, 512), (396, 566), (374, 634), (322, 690), (248, 712), (196, 676), (178, 612), (192, 552),
    (178, 506), (136, 458), (98, 400), (80, 330), (92, 258), (136, 204), (188, 186), (240, 150),
]
BEACH_CENTRE = (96.0, 330.0)
BEACH_RADIUS = 165.0
ISLAND = (500.0, 330.0, 44.0, 27.0)
POND = (560.0, -640.0, 62.0, 38.0)

# (x, z, length, width, bearing from north, height above the ground).
HILLS_NORTH = [
    (-740, -760, 560, 300, 155, 15), (-430, -560, 420, 230, 150, 11), (130, -760, 520, 270, 158, 14),
    (420, -420, 400, 220, 150, 10), (850, -760, 480, 280, 155, 15),
]
KNOLLS = [(800, -130, 430, 300, 160, 25), (905, 130, 230, 170, 150, 11)]
BIRCH_HILLS = [(-600, 600, 420, 230, 152, 9), (-250, 840, 330, 180, 150, 7)]
# Openings in the forest: (x, z, radius).
CLEARINGS = [(265, -560, 105), (-560, -330, 120), (-30, -600, 75), (130, 850, 95), (560, 850, 80),
             (610, -60, 85)]

# The main road's drawn points; it starts just inside the west edge.
ROAD = [(-1023, 250), (-820, 262), (-600, 215), (-390, 130), (-220, 78), (-70, 60)]


def smooth(a, b, v):
    t = np.clip((v - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def soft_min(a, b, k):
    t = np.clip(.5 + .5 * (b - a) / k, 0, 1)
    return b + (a - b) * t - k * t * (1 - t)


def noise(seed, wave):
    """Smooth noise of unit deviation with features about `wave` metres across."""
    pad = int(3 * wave / CELL)
    raw = np.random.default_rng(seed).normal(size=(N + 2 * pad, N + 2 * pad))
    raw = ndimage.gaussian_filter(raw, wave / CELL / 3)[pad:-pad, pad:-pad]
    return raw / raw.std()


def spline(points, step=2.0, closed=False):
    p = np.array(points, float)
    if closed:
        p = np.vstack([p, p[:1]])
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(p[:, :2], axis=0).T))]
    t = np.arange(0, s[-1] + (0 if closed else step / 2), step)
    line = CubicSpline(s, p[:, :2], bc_type="periodic" if closed else "natural")(t)
    return np.c_[line, np.interp(t, s, p[:, 2])] if p.shape[1] > 2 else line


def nearest(line):
    d, i = cKDTree(line[:, :2]).query(np.c_[X.ravel(), Z.ravel()])
    return d.reshape(X.shape), i.reshape(X.shape)


def stream(points):
    """Signed distance to a river's bank, negative in the water."""
    line = spline(points)
    d, i = nearest(line)
    return d - line[i, 2] / 2


def outline(points):
    """Signed distance to a closed shore, negative inside."""
    line = spline(points, closed=True)
    d, _ = nearest(line)
    inside = np.zeros(X.shape, bool)
    for (x0, z0), (x1, z1) in zip(line, np.roll(line, -1, axis=0)):
        if z0 == z1:
            continue
        rows = (Z > min(z0, z1)) & (Z <= max(z0, z1))
        inside ^= rows & (X < x0 + (Z - z0) * (x1 - x0) / (z1 - z0))
    return np.where(inside, -d, d)


def blob(cx, cz, rx, rz, seed, wobble):
    """Signed distance, near enough, to a wobbly ellipse."""
    r = np.hypot((X - cx) / rx, (Z - cz) / rz)
    return (r - 1) * min(rx, rz) + wobble * noise(seed, 60)


def hill(cx, cz, length, width, bearing, height=1.0):
    a = np.radians(bearing)
    along = (X - cx) * np.sin(a) - (Z - cz) * np.cos(a)
    across = (X - cx) * np.cos(a) + (Z - cz) * np.sin(a)
    return height * np.exp(-1.4 * ((along / (length / 2)) ** 2 + (across / (width / 2)) ** 2))


def hills(shapes):
    return sum(hill(*shape) for shape in shapes)


def cover(shapes):
    """The strongest of the hills at each sample, 1 at a top."""
    return np.max([hill(*shape[:5]) for shape in shapes], axis=0)


def build():
    # Water: one lake level throughout, and a pond of its own level in the north-east woods.
    ripple = 4.5 * noise(1, 90) + 1.6 * noise(2, 38)
    island = blob(*ISLAND, 3, 4)
    beach = smooth(BEACH_RADIUS, BEACH_RADIUS - 85, np.hypot(X - BEACH_CENTRE[0], Z - BEACH_CENTRE[1]))
    lake = outline(LAKE)
    ripple *= (1 - .8 * beach) * (1 - .6 * smooth(0, 60, lake))     # rivers keep their width
    shore = soft_min(soft_min(stream(RIVER_IN), lake, 14), stream(RIVER_OUT), 14)
    shore = np.maximum(shore + ripple, -island)
    pond = blob(*POND, 4, 9)

    # Dry land, before its banks: rising softly from the water, then the hills.
    dw = np.maximum(shore, 0)
    land = LAKE_LEVEL + 1.7 + 5.5 * (1 - np.exp(-dw / 260))
    land += 1.0 * noise(5, 300) * smooth(30, 160, dw) + .16 * noise(6, 80) * smooth(15, 70, dw)
    north, knoll, birch = cover(HILLS_NORTH), cover(KNOLLS), cover(BIRCH_HILLS)
    land += hills(HILLS_NORTH) + hills(KNOLLS) + hills(BIRCH_HILLS)
    land += (.55 * noise(7, 90)) * smooth(.3, .7, north)
    land += (1.5 * noise(8, 60) + .4 * noise(9, 28)) * smooth(.35, .75, knoll)
    town_d = np.hypot((X - TOWN[0]) / 1.15, Z - TOWN[1])
    terrace = smooth(330, 190, town_d)
    land = land * (1 - terrace) + (LAKE_LEVEL + 1.9 + .010 * dw) * terrace
    hollow = smooth(190, 60, pond)
    land = land * (1 - hollow) + (POND_LEVEL + 1.3 + .02 * np.maximum(pond, 0)) * hollow
    land = np.maximum(land, LAKE_LEVEL + 1.5)

    # Banks meet the water at its level, so the shore follows the outline and not the grid.
    h = LAKE_LEVEL + soft_min((.13 - .09 * beach) * dw, land - LAKE_LEVEL, 1.2)
    h = np.where(pond > 0, np.minimum(h, POND_LEVEL + soft_min(.10 * np.maximum(pond, 0), land - POND_LEVEL + 9 * smooth(60, 200, pond), 1.0)), h)
    deep = 5.0
    bed = LAKE_LEVEL - deep * (1 - np.exp(np.minimum(shore, 0) * (.17 - .135 * beach) / deep))
    h = np.where(shore <= 0, bed, h)
    h = np.where(pond <= 0, POND_LEVEL - 2.5 * (1 - np.exp(pond * .14 / 2.5)), h).astype(np.float32)

    # Ground cover. Forest where the woods field is positive; its edge wanders at three scales.
    wander = 75 * noise(10, 330) + 34 * noise(11, 130) + 11 * noise(12, 48)
    woods = -330 - .10 * X - Z                                      # the north
    woods = np.maximum(woods, X - 560 + .25 * np.abs(Z - 100))      # the east
    woods = np.maximum(woods, .8 * (Z - 700 + .15 * X))             # the south
    woods = np.maximum(woods, 190 * (birch - .3))
    woods = np.maximum(woods, 95 * (noise(13, 210) - 1.05) * smooth(260, 420, town_d) - 20)  # copses
    woods = woods + wander
    for x, z, r in CLEARINGS:
        gap = np.hypot(X - x, Z - z) - r + 20 * noise(14, 110) + 8 * noise(15, 45)
        woods = np.minimum(woods, gap)
    woods = np.minimum(woods, town_d - 250 + 24 * noise(16, 90))
    # The road's own strip stays open.
    road_d, _ = nearest(spline(ROAD))
    woods = np.minimum(woods, road_d - 26 + 9 * noise(17, 60))

    biome = np.full(X.shape, MEADOW, np.uint8)
    forest = woods > 0
    biome[forest] = MESIC
    # Birch and alder: the southern hills, stretches of the forest edge, and the lake's shore.
    leafy = (birch > .22) | ((woods < 42) & (noise(18, 170) > .25)) | ((shore < 45) & (noise(19, 150) > -.35))
    biome[forest & leafy] = HERB
    # Bank trees outside the forest, in runs, away from the beach and the town's shore.
    banks = (shore > 5) & (shore < 24 + 8 * noise(20, 60)) & (noise(21, 140) > .35) & (beach < .02)
    biome[banks & (town_d > 215)] = HERB
    biome[(knoll + .11 * noise(22, 65) > .55)] = ROCKY
    biome[(island < 0) & (shore > 0)] = MESIC
    mire = (pond < 34 + 13 * noise(23, 70)) & (pond > 0)
    biome[mire] = OPEN_MIRE
    sand = (shore > 0) & (shore < 25 + 4 * noise(24, 70)) & (beach > .35)
    biome[sand] = BEACH
    biome[(shore <= 0) | (pond <= 0)] = WATER

    fills, open_fills = [], []
    depth = np.zeros(X.shape, np.float32)
    for x, z, level in ((400.0, 400.0, LAKE_LEVEL), (POND[0], POND[1], POND_LEVEL)):
        labels, _ = ndimage.label(h <= level)
        wet = labels == labels[int((z + SIDE / 2) / CELL), int((x + SIDE / 2) / CELL)]
        depth = np.maximum(depth, np.where(wet, level - h, 0))
        at_edge = wet[0].any() or wet[-1].any() or wet[:, 0].any() or wet[:, -1].any()
        (open_fills if at_edge else fills).append((x, z, level))
    return dict(height=h, biome=biome, shore=shore, pond=pond, depth=depth, fills=fills, open_fills=open_fills)


def road_points():
    """The road as the road tool would draw it: a point every 20 m or so."""
    line = spline(ROAD, step=20.0)
    line[-1] = ROAD[-1]
    return [(round(float(x), 2), round(float(z), 2)) for x, z in line]


def report(world):
    h, wet = world["height"], (world["shore"] <= 0) | (world["pond"] <= 0)
    flooded = world["depth"] > 0
    gz, gx = np.gradient(np.maximum(h, np.where(world["shore"] <= 0, LAKE_LEVEL, 0)), CELL)
    slope = np.hypot(gx, gz) * 100
    dry = ~wet
    road = np.array(road_points())
    at = [(road[:, 1] + SIDE / 2) / CELL, (road[:, 0] + SIDE / 2) / CELL]
    profile = ndimage.map_coordinates(h, at, order=1)
    run = np.hypot(*np.diff(road, axis=0).T)
    town = (np.hypot(X - TOWN[0], Z - TOWN[1]) < 200) & dry
    forest = np.isin(world["biome"], [MESIC, HERB, ROCKY])
    return {
        "under_3_pct": round(float((slope[dry] < 3).mean() * 100)),
        "under_8_pct": round(float((slope[dry] < 8).mean() * 100)),
        "steepest_pct": round(float(slope[dry].max())),
        "town_98th_pct": round(float(np.percentile(slope[town], 98)), 1),
        "land_m": [round(float(h[dry].min()), 2), round(float(h.max()), 1)],
        "water_pct": round(float(wet.mean() * 100), 1),
        "forest_pct": round(float(forest.mean() * 100)),
        "beach_ha": round(float((world["biome"] == BEACH).sum() * CELL ** 2 / 1e4), 2),
        "flood_differs": int((flooded != wet).sum()),
        "road_grade_pct": round(float((np.abs(np.diff(profile)) / run).max() * 100), 1),
        "road_m": round(float(run.sum())),
        "fills": [world["fills"], world["open_fills"]],
    }


SCHEMA = """
CREATE TABLE world_definition_meta(
    format_version INTEGER NOT NULL, name TEXT NOT NULL, width_m REAL NOT NULL,
    height_m REAL NOT NULL, terrain_cell_m REAL NOT NULL, terrain_chunk_m REAL NOT NULL,
    terrain_base_elevation_m REAL NOT NULL, env_cell_m REAL NOT NULL, zone_cell_m REAL NOT NULL
);
CREATE TABLE world_terrain_chunks(
    chunk_x INTEGER NOT NULL, chunk_z INTEGER NOT NULL, width_samples INTEGER NOT NULL,
    height_samples INTEGER NOT NULL, source_height_blob_f32_le BLOB NOT NULL,
    PRIMARY KEY(chunk_x, chunk_z)
);
CREATE TABLE world_lake_fills(
    world_x REAL NOT NULL, world_z REAL NOT NULL, surface_elevation_m REAL NOT NULL
);
CREATE TABLE world_open_water_fills(
    world_x REAL NOT NULL, world_z REAL NOT NULL, surface_elevation_m REAL NOT NULL
);
CREATE TABLE world_resource_deposit_chunks(
    resource_id TEXT NOT NULL, chunk_x INTEGER NOT NULL, chunk_z INTEGER NOT NULL,
    width_samples INTEGER NOT NULL, height_samples INTEGER NOT NULL,
    richness_blob_u16_le BLOB NOT NULL, PRIMARY KEY(resource_id, chunk_x, chunk_z)
);
CREATE TABLE world_biome_chunks(
    chunk_x INTEGER NOT NULL, chunk_z INTEGER NOT NULL, width_samples INTEGER NOT NULL,
    height_samples INTEGER NOT NULL, class_blob_u8 BLOB NOT NULL, PRIMARY KEY(chunk_x, chunk_z)
);
CREATE TABLE world_starting_roads(
    road INTEGER NOT NULL, point INTEGER NOT NULL, world_x REAL NOT NULL, world_z REAL NOT NULL,
    fwd_lanes INTEGER NOT NULL, bkw_lanes INTEGER NOT NULL, PRIMARY KEY(road, point)
);
"""


def write(path, world):
    path.unlink(missing_ok=True)
    db = sqlite3.connect(path)
    db.executescript(SCHEMA)
    db.execute("INSERT INTO world_definition_meta VALUES (?,?,?,?,?,?,?,?,?)",
               (FORMAT_VERSION, path.stem, SIDE, SIDE, CELL, CHUNK_M, LAKE_LEVEL, 40.0, 10.0))
    span = int(CHUNK_M / CELL)
    for table, grid, kind in (("world_terrain_chunks", world["height"], "<f4"),
                              ("world_biome_chunks", world["biome"], "u1")):
        for z in range(0, N, span):
            for x in range(0, N, span):
                part = grid[z:z + span, x:x + span]
                db.execute(f"INSERT INTO {table} VALUES (?,?,?,?,?)",
                           (x // span, z // span, part.shape[1], part.shape[0], part.astype(kind).tobytes()))
    db.executemany("INSERT INTO world_lake_fills VALUES (?,?,?)", world["fills"])
    db.executemany("INSERT INTO world_open_water_fills VALUES (?,?,?)", world["open_fills"])
    db.executemany("INSERT INTO world_starting_roads VALUES (0,?,?,?,1,1)",
                   [(i, x, z) for i, (x, z) in enumerate(road_points())])
    db.commit()
    db.execute("VACUUM")
    db.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--output", type=Path, help="world file; its name is the New Game entry")
    parser.add_argument("--preview", type=Path, help="also write the grids as .npz")
    args = parser.parse_args()
    world = build()
    stats = report(world)
    print(json.dumps(stats))
    if stats["flood_differs"]:
        raise SystemExit("the game would flood other ground than the drawn water")
    if args.output:
        write(args.output, world)
    if args.preview:
        np.savez_compressed(args.preview, height=world["height"], biome=world["biome"],
                            shore=np.minimum(world["shore"], world["pond"]),
                            level=np.where(world["pond"] < 100, POND_LEVEL, LAKE_LEVEL), road=np.array(road_points()))


if __name__ == "__main__":
    main()
