#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Synthesizes the helicopter's sounds (docs/sound.md "The helicopter").

    python3 tools/sounds/helicopter_sounds.py godot/assets/sounds/world/drive

Needs numpy. Everything is computed here, no recordings, with the tools of drive_sounds.py beside it.
Each loop holds the rotor at full speed; the game bends its pitch with the rotor's.
"""
import sys
from pathlib import Path

import numpy as np

from drive_sounds import SR, circle, freqs, high, low, noise, peak_at, slow, write

TURNS_S = 6.5                   # helicopter_body.gd's ROTOR_RAD_S
BLADES = 4
SECONDS = 4.0                   # 26 turns: a whole number, so the loop has no seam


def passes(width, uneven, seed):
    """One soft pulse a blade, each blade a little unlike the others: 1 at its peak."""
    n = int(SR * SECONDS)
    turn = np.arange(n) / SR * TURNS_S * BLADES
    rng = np.random.default_rng(seed)
    size = 1 + uneven * rng.standard_normal(BLADES)
    late = 0.25 * uneven * rng.standard_normal(BLADES)
    out = np.zeros(n)
    which = np.floor(turn).astype(int) % BLADES
    for blade in range(BLADES):
        for shift in (-1, 0, 1):    # The pulse reaches into its neighbours' time.
            at = (turn % 1) - 0.5 - late[blade] + shift
            out += size[blade] * np.exp(-(at / width) ** 2) * ((which + shift) % BLADES == blade)
    return out


def rotor(seed):
    """The even beat of the blades: a low thump and the air each one pushes."""
    n = int(SR * SECONDS)
    f = freqs(n)
    rng = np.random.default_rng(seed)
    beat = passes(0.12, 0.06, seed)
    thump = circle(beat, high(f, 70, 3) * low(f, 190, 2) * peak_at(f, 104, 1.2, 2.2))
    air = circle(noise(rng, n), high(f, 90) * low(f, 520, 2))
    air *= 0.22 + passes(0.24, 0.05, seed + 1) ** 1.3
    return thump / thump.std() + 0.75 * air / air.std() * (1 + 0.10 * slow(rng, n, 1.5))


def slap(seed):
    """The harder beat as the blades bite, in a climb or a bend: shorter, still without a crack."""
    n = int(SR * SECONDS)
    f = freqs(n)
    rng = np.random.default_rng(seed)
    beat = passes(0.075, 0.10, seed)
    body = circle(beat, high(f, 80) * low(f, 300, 2) * peak_at(f, 150, 1.0, 2.0))
    air = circle(noise(rng, n), high(f, 180) * low(f, 900, 2)) * beat ** 1.5
    return body / body.std() + 0.40 * air / air.std()


def turbine(seed):
    """Two small engines behind their cowls: a dull rush with a soft, slightly unsteady tone in it."""
    n = int(SR * SECONDS)
    f = freqs(n)
    t = np.arange(n) / SR
    rng = np.random.default_rng(seed)
    rush = circle(noise(rng, n), high(f, 220) * low(f, 1100, 2) * peak_at(f, 640, 1.5, 1.8))
    tone = np.zeros(n)
    for hz, size in ((412.0, 1.0), (415.0, 0.8), (824.5, 0.25)):    # Whole turns in the loop.
        sway = np.cumsum(slow(rng, n, 2.0)) / SR
        tone += size * np.sin(2 * np.pi * hz * t + 1.2 * (sway - np.linspace(0, sway[-1], n)))
    return rush / rush.std() + 0.38 * tone / tone.std()


if __name__ == "__main__":
    out = Path(sys.argv[1])
    loop = {"loop": "true"}
    write(out, "heli_rotor", rotor(21), {**loop, "volume_db": -10.0}, rms=0.2)
    write(out, "heli_slap", slap(33), {**loop, "volume_db": -13.0}, rms=0.2)
    write(out, "heli_turbine", turbine(45), {**loop, "volume_db": -21.0}, rms=0.2)
