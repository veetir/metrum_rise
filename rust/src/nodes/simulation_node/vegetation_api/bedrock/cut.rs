// SPDX-License-Identifier: GPL-3.0-or-later

//! Clip the metre lattice to local engineering footprints and close the exposed rim.

use super::*;

pub(super) fn contains([a, b, _, d]: [Vector2; 4], p: Vector2) -> bool {
    [b - a, d - a]
        .into_iter()
        .all(|axis| (0.0..=axis.length_squared()).contains(&(p - a).dot(axis)))
}

// Bucket the oriented lot rectangles once, outside the simulation lock.
pub(super) fn buckets(
    origin: Vector2,
    width: usize,
    lots: &[[Vector2; 4]],
) -> Vec<Vec<[Vector2; 4]>> {
    if lots.is_empty() {
        return Vec::new();
    }
    let mut result = vec![Vec::new(); width * width];
    for &lot in lots {
        let local = lot.map(|p| (p - origin) / 8.0);
        let range = |v: [f32; 4]| {
            let lo = v.into_iter().fold(f32::INFINITY, f32::min);
            let hi = v.into_iter().fold(f32::NEG_INFINITY, f32::max);
            (lo.ceil() as usize).saturating_sub(1)..(hi as usize + 1).min(width)
        };
        for z in range(local.map(|p| p.y)) {
            for x in range(local.map(|p| p.x)) {
                result[z * width + x].push(lot);
            }
        }
    }
    result
}

impl Slabs {
    // Keep an unbroken rim at both LODs. A mixed tile reuses its clipped indices.
    pub(super) fn clip(
        &mut self,
        base: i32,
        open: &[bool; 81],
        mut free: impl FnMut(Vector2) -> bool,
    ) {
        let first = self.near.len();
        for z in 0..8 {
            for x in 0..8 {
                let k = base + 9 * z + x;
                let quad = [k, k + 1, k + 9, k + 10];
                if quad.iter().all(|&i| self.heights[i as usize].x <= 0.0) {
                    continue;
                }
                for tri in faces(quad, |i| self.positions[i as usize].y) {
                    let mut rim = [0; 2];
                    let mut poly = [0; 4];
                    let mut n = 0;
                    for j in 0..3 {
                        let a = tri[j];
                        let b = tri[(j + 1) % 3];
                        let inside = open[(a - base) as usize];
                        if inside {
                            poly[n] = a;
                            n += 1;
                        }
                        if inside == open[(b - base) as usize] {
                            continue;
                        }
                        // Always bisect from the retained side so adjoining faces agree.
                        let (u, v) = if inside { (a, b) } else { (b, a) };
                        let i = self.intersect(u as usize, v as usize, &mut free);
                        rim[usize::from(!inside)] = i;
                        poly[n] = i;
                        n += 1;
                    }
                    if n < 3 {
                        continue;
                    }
                    self.near.extend_from_slice(&poly[..3]);
                    if n == 4 {
                        self.near.extend([poly[0], poly[2], poly[3]]);
                    }
                    if rim[0] != rim[1] {
                        self.wall(rim);
                    }
                }
            }
        }
        self.far.extend_from_slice(&self.near[first..]);
    }

    fn intersect(&mut self, a: usize, b: usize, free: &mut impl FnMut(Vector2) -> bool) -> i32 {
        let at = |t| self.positions[a].lerp(self.positions[b], t);
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..8 {
            let mid = (lo + hi) * 0.5;
            let p = at(mid);
            if free(Vector2::new(p.x, p.z)) {
                lo = mid
            } else {
                hi = mid
            }
        }
        let i = self.positions.len() as i32;
        self.positions.push(at(lo));
        self.normals
            .push(self.normals[a].lerp(self.normals[b], lo).normalized());
        self.heights.push(self.heights[a].lerp(self.heights[b], lo));
        i
    }

    fn wall(&mut self, [a, b]: [i32; 2]) {
        let edge = self.positions[b as usize] - self.positions[a as usize];
        let normal = Vector3::DOWN.cross(-edge);
        if normal.length_squared() < 1e-10 {
            return;
        }
        let k = self.positions.len() as i32;
        for i in [b, a] {
            let p = self.positions[i as usize];
            let h = self.heights[i as usize];
            // Bury the toe past the terrain tessellation. Keep granite on the
            // fresh face and let the existing soil gradient gather at its foot.
            let drop = h.x.max(0.0) + 0.55;
            self.positions.extend([p, p + Vector3::DOWN * drop]);
            self.heights.extend([h, h - Vector2::splat(drop)]);
        }
        self.normals.extend([normal.normalized(); 4]);
        self.near.extend([k, k + 2, k + 1, k + 1, k + 2, k + 3]);
    }
}
