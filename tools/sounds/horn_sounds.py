#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Synthesizes the driven vehicles' horns and the ambulance's siren (docs/sound.md "The driven vehicle").

    python3 tools/sounds/horn_sounds.py godot/assets/sounds/world/drive

Needs numpy. Each function returns one loop whose end runs into its start: whole cycles, filtered on
a circle.
"""
import sys
from pathlib import Path

import numpy as np

from drive_sounds import SR, write


def freqs(n):
    return np.fft.rfftfreq(n, 1 / SR)


def circle(x, gain):
    return np.fft.irfft(np.fft.rfft(x) * gain, len(x))


def low(f, cut, order=2):
    return 1 / np.sqrt(1 + (f / cut) ** (2 * order))


def high(f, cut, order=2):
    return 1 / np.sqrt(1 + (cut / np.maximum(f, 0.1)) ** (2 * order))


def bell(f, centre, q, gain):
    r = np.maximum(f, 1.0) / centre
    return 1 + (gain - 1) / (1 + (q * (r - 1 / r)) ** 2)


def tone(phase, partials):
    return sum(a * np.sin(2 * np.pi * k * phase) for k, a in partials.items())


def siren():
    """A rounded electronic sweep with a quiet octave divider."""
    n = round(4.75 * SR)
    t = np.arange(n) / n
    rise = 0.37
    ramp = np.where(t < rise, t / rise, (1 - t) / (1 - rise))
    # Ease the turns without lingering on the high note.
    sweep = ramp - 0.59 * np.sin(2 * np.pi * ramp) / (2 * np.pi)
    pitch = 475 * 2.09 ** sweep
    phase = np.cumsum(pitch) / SR
    phase *= 2 * round(phase[-1] / 2) / phase[-1]
    body = tone(phase, {0.5: 0.14, 1: 1, 1.5: 0.045, 2: 0.34, 3: 0.225, 4: 0.075})
    x = body * (1 - 0.22 * sweep ** 2)
    f = freqs(n)
    return circle(x, high(f, 175) * low(f, 2200, 5) * low(f, 2650, 12))


def horns(notes, spectrum, flutter, breath, seed):
    """Independent diaphragms with pressure fluctuations shared by their harmonics."""
    n = 4 * SR
    t = np.arange(n) / n
    f = freqs(n)
    rng = np.random.default_rng(seed)

    def noise(lo, hi):
        y = circle(rng.standard_normal(n), high(f, lo) * low(f, hi, 4))
        return y / y.std()

    pressure = noise(2, 9)
    x = np.zeros(n)
    for hz, weight in notes:
        flutter_wave = noise(16, 48)
        phase = round(hz * n / SR) * t + rng.random()
        phase += flutter * (pressure + 0.48 * flutter_wave)
        # A steep pressure front and a softer return, rounded at the bell.
        voice = tone(phase, dict(enumerate(spectrum, 1)))
        x += weight * voice * (1 + flutter * (2 * pressure + 4 * flutter_wave))
    return x + breath * noise(420, 2300)


def air_horn():
    """Two low trumpets and a shorter bell beating against the second harmonic."""
    x = horns([(162, 1), (204, .96), (328.5, .76)],
              [1, .83, .78, .68, .59, .54, .43, .39, .33, .29, .24, .20, .16, .12, .09],
              .011, .075, 3)
    # Compress the combined pressure peaks to bring out the rasp between notes.
    x = np.tanh(.94 * x) + .17 * x
    f = freqs(len(x))
    return circle(x, high(f, 120) * bell(f, 770, .95, 2.05) * low(f, 2600, 5))


def car_horn():
    """Paired high and low snail horns."""
    x = horns([(407, 1), (507.5, .88)], [1, .62, .46, .29, .19, .10, .055],
              .003, .018, 5)
    f = freqs(len(x))
    return circle(np.tanh(.72 * x), high(f, 310) * bell(f, 1350, 1.25, 1.46) * low(f, 2600, 4))


def truck_horn():
    """Long air horns a fifth apart."""
    x = horns([(103, 1), (153, .74)],
              [1, .98, .83, .64, .50, .39, .31, .23, .18, .15, .12, .09, .07, .05],
              .008, .055, 7)
    f = freqs(len(x))
    return circle(np.tanh(.65 * x) + .24 * x,
                  high(f, 80) * bell(f, 370, .92, 1.55) * low(f, 1650, 4))


if __name__ == "__main__":
    out = Path(sys.argv[1])
    for name, loop, level in (("siren", siren(), -19.0), ("air_horn", air_horn(), -8.0),
                              ("car_horn", car_horn(), -12.0), ("truck_horn", truck_horn(), -9.0)):
        write(out, name, loop, {"loop": "true", "volume_db": level}, rms=0.2)
