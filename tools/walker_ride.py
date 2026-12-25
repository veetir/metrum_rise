#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""
The walkers' riding clip: a figure seated on a bicycle, pedalling (docs/vehicles.md "Bicycles").

  blender -b --factory-startup -P tools/walker_ride.py -- <figure folder> [name ...]

Like `walker_run.py` it finds the figure's skeleton from its baked walk, then poses that: hips on
the saddle, a foot on each pedal through one turn of the crank, hands on the grips. The places
touched are `bicycles.py` RIDER, the same on every bike, so a new figure needs only this script run
on it, and the bikes nothing. It writes `<who>_vat_ride.exr` in the walk's layout; row 0 has the
right pedal at the top, and the last row is one turn on.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bicycles
import walker_run as figure

BONES = figure.BONES
# The hip joints over the saddle, and behind its middle.
SEAT_LIFT, SEAT_BACK = 0.085, 0.0


def between(a, b):
    """The shortest turn that takes direction `a` to `b`."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), a @ b
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k / (1 + c)


def bend(start, end, upper, lower, pole):
    """The middle joint of a two-bone limb from `start` to `end`, bent towards `pole`; and the end reached."""
    way = end - start
    far = np.linalg.norm(way)
    way /= far
    held = min(far, (upper + lower) * 0.998)
    along = (upper**2 + held**2 - lower**2) / (2 * held)
    out = pole - way * (pole @ way)
    out /= np.linalg.norm(out)
    return start + way * along + out * math.sqrt(max(upper**2 - along**2, 0)), start + way * held, far - held


def ride(rest, walk):
    motion, label, weights, joint = figure.skeleton(rest, walk)
    rider = bicycles.RIDER
    frames = len(walk)

    def points(name):
        return rest[label == BONES.index(name)]

    # Each foot flat, as in the run: its own lowest pose, the sole's drop and where the ball is.
    flat, sole = {}, {}
    for side in "LR":
        k = BONES.index("foot" + side)
        own = points("foot" + side)
        spread = [np.ptp((own @ motion[k][f][0].T + motion[k][f][1])[:, 1]) for f in range(frames)]
        flat[side] = motion[k][int(np.argmin(spread))][0]
        placed = (own - joint["foot" + side]) @ flat[side].T
        low, high = placed[:, 2].min(), placed[:, 2].max()
        sole[side] = np.array([placed[:, 0].mean(), placed[:, 1].min(), low + 0.68 * (high - low)])
    level = {}
    for name in ("pelvis", "chest", "head"):
        u, _, vt = np.linalg.svd(sum(turn for turn, _ in motion[BONES.index(name)]))
        level[name] = u @ vt
    # The end of each mitten hand, which closes round the grip.
    hand = {}
    for side in "LR":
        fore = points("farm" + side)
        tip = fore[fore[:, 1].argsort()[:12]].mean(0)
        hand[side] = tip + (joint["farm" + side] - tip) * 0.05

    clip, short = np.zeros_like(walk), {"leg": 0.0, "arm": 0.0}
    middle = (joint["thighL"] + joint["thighR"]) / 2
    for f in range(frames):
        a = 2 * math.pi * f / (frames - 1)
        turn, at = {}, {}
        rock = math.sin(a)
        turn["pelvis"] = figure.turn_z(0.025 * rock) @ figure.turn_x(-0.16) @ level["pelvis"]
        turn["chest"] = figure.turn_z(-0.02 * rock) @ figure.turn_x(-0.24) @ level["chest"]
        turn["head"] = figure.turn_x(-0.02) @ level["head"]
        origin = np.array([0.0, rider["saddle"][0] + SEAT_LIFT, rider["saddle"][1] - SEAT_BACK])
        at["pelvis"] = lambda p: origin + turn["pelvis"] @ (p - middle)

        def hang(name, parent):
            here = at[parent](joint[name])
            at[name] = lambda p, t=turn[name], j=joint[name], h=here: h + t @ (p - j)
            return here

        hang("chest", "pelvis")
        hang("head", "chest")
        for side, out, up in (("R", -1.0, 1.0), ("L", 1.0, -1.0)):
            pedal = np.array([out * rider["pedal_side"],
                              rider["crank"][0] + up * rider["crank_length"] * math.cos(a) + 0.012,
                              rider["crank"][1] + up * rider["crank_length"] * math.sin(a)])
            # The heel drops a little as the leg pushes down and lifts coming up.
            pitch = -0.16 + 0.10 * up * math.sin(a) - 0.10 * (1 - up * math.cos(a)) / 2
            turn["foot" + side] = figure.turn_x(pitch) @ flat[side]
            ankle = pedal - figure.turn_x(pitch) @ sole[side]
            start = at["pelvis"](joint["thigh" + side])
            thigh, shin = joint["shin" + side] - joint["thigh" + side], joint["foot" + side] - joint["shin" + side]
            knee, ankle, off = bend(start, ankle, np.linalg.norm(thigh), np.linalg.norm(shin),
                                    np.array([out * 0.12, 0.35, 1.0]))
            short["leg"] = max(short["leg"], off)
            turn["thigh" + side] = between(thigh, knee - start)
            hang("thigh" + side, "pelvis")
            turn["shin" + side] = between(shin, ankle - knee)
            hang("shin" + side, "thigh" + side)
            hang("foot" + side, "shin" + side)
            grip = np.array([out * rider["grip_side"], rider["grip"][0] + 0.025, rider["grip"][1] - 0.015])
            start = at["chest"](joint["uarm" + side])
            upper, lower = joint["farm" + side] - joint["uarm" + side], hand[side] - joint["farm" + side]
            elbow, held, off = bend(start, grip, np.linalg.norm(upper), np.linalg.norm(lower),
                                    np.array([out * 0.55, -1.0, -0.35]))
            short["arm"] = max(short["arm"], off)
            turn["uarm" + side] = between(upper, elbow - start)
            hang("uarm" + side, "chest")
            turn["farm" + side] = between(lower, held - elbow)
            hang("farm" + side, "uarm" + side)
        posed = np.zeros_like(rest)
        for k, name in enumerate(BONES):
            posed += weights[:, k:k + 1] * (rest @ turn[name].T + at[name](np.zeros(3)))
        clip[f] = posed - rest
    print("RIDE short of the pedals by %.0f mm at most, of the grips by %.0f mm" % (1000 * short["leg"], 1000 * short["arm"]))
    return clip


if __name__ == "__main__":
    folder, *names = sys.argv[sys.argv.index("--") + 1:]
    for who in names or ("male", "female"):
        rest, walk, _ = figure.read(folder, who)
        figure.write(f"{folder}/{who}_vat_ride.exr", ride(rest, walk))
