// SPDX-License-Identifier: GPL-3.0-or-later

//! The mesh of a square of ground for the web version: as few triangles as follow the game's
//! half-metre lattice to [`ERROR_M`], with the paving and the lawns cut out of them exactly.

/// Lattice cells along a square's side, and its points.
pub(super) const CELLS: usize = 128;
pub(super) const SIDE: usize = CELLS + 1;
/// Lattice spacing, metres.
pub(super) const STEP_M: f64 = 0.5;
/// How far the mesh may lie from the lattice, metres.
const ERROR_M: f32 = 0.02;

/// The triangles over the lattice heights `h` ([`SIDE`] a row): corners as lattice indices.
/// Right triangles halved at their long side until they fit, so no crack opens inside the
/// square; its sides may differ from the next square's by [`ERROR_M`]. O(points).
pub(super) fn triangles(h: &[f32]) -> Vec<[usize; 3]> {
    let mut error = vec![0.0f32; SIDE * SIDE];

    // Every triangle of the halving, the same for each square.
    static ALL: std::sync::LazyLock<Vec<[u16; 5]>> = std::sync::LazyLock::new(|| {
        (0..CELLS * CELLS * 2 - 2).map(|i| {
            let [a, b, c] = corners(i + 2);
            [a, b, middle(a, b), middle(a, c), middle(b, c)].map(|k| k as u16)
        }).collect()
    });
    let parents = ALL.len() - CELLS * CELLS;
    // From the smallest up, so that a triangle knows the worst of its halves.
    for (i, triangle) in ALL.iter().enumerate().rev() {
        let [a, b, m, l, r] = triangle.map(usize::from);
        error[m] = error[m].max(((h[a] + h[b]) * 0.5 - h[m]).abs());
        if i < parents {
            error[m] = error[m].max(error[l]).max(error[r]);
        }
    }
    let last = SIDE * SIDE - 1;
    let mut open = vec![[0, last, CELLS], [last, 0, CELLS * SIDE]];
    let mut out = Vec::new();
    while let Some([a, b, c]) = open.pop() {
        let m = middle(a, b);
        let legs = (a % SIDE).abs_diff(c % SIDE) + (a / SIDE).abs_diff(c / SIDE);
        if legs > 1 && error[m] > ERROR_M {
            open.extend([[c, a, m], [b, c, m]]);
        } else {
            out.push([a, b, c]);
        }
    }
    out
}

fn middle(a: usize, b: usize) -> usize {
    ((a / SIDE + b / SIDE) / 2) * SIDE + (a % SIDE + b % SIDE) / 2
}

// The corners of triangle `id` of the halving: its bits say which half was taken.
fn corners(mut id: usize) -> [usize; 3] {
    let last = SIDE * SIDE - 1;
    let ([mut a, mut b], mut c) =
        if id & 1 == 1 { ([0, last], CELLS) } else { ([last, 0], CELLS * SIDE) };
    loop {
        id >>= 1;
        if id <= 1 {
            return [a, b, c];
        }
        let m = middle(a, b);
        if id & 1 == 1 {
            (b, a, c) = (a, c, m);
        } else {
            (a, b, c) = (b, c, m);
        }
    }
}

/// A point of the ground: x, height, z.
pub(super) type P = [f64; 3];

/// A convex outline on the plan, its corners counter-clockwise as (x, z), with what it is.
pub(super) struct Cut {
    pub(super) what: u32,
    pub(super) outline: Vec<[f64; 2]>,
    pub(super) bounds: [f64; 4],
}

impl Cut {
    /// The triangles of a simple outline of either direction. O(corners cubed) at worst.
    pub(super) fn of(what: u32, outline: &[[f64; 2]], out: &mut Vec<Self>) {
        let area: f64 = (0..outline.len())
            .map(|i| cross([0.0; 2], outline[i], outline[(i + 1) % outline.len()]))
            .sum();
        let mut left = outline.to_vec();
        if area < 0.0 {
            left.reverse();
        }
        while left.len() > 2 {
            let n = left.len();
            let ear = (0..n).find(|&i| {
                let [a, b, c] = [left[(i + n - 1) % n], left[i], left[(i + 1) % n]];
                cross(a, b, c) > 1e-9
                    && !left.iter().any(|&p| {
                        ![a, b, c].contains(&p)
                            && cross(a, b, p) >= 0.0
                            && cross(b, c, p) >= 0.0
                            && cross(c, a, p) >= 0.0
                    })
            });
            // Corners on one line have no ear of their own and are left out.
            let i = ear.unwrap_or(0);
            if ear.is_some() {
                let outline = vec![left[(i + n - 1) % n], left[i], left[(i + 1) % n]];
                out.push(Self { what, bounds: bounds(&outline), outline });
            }
            left.remove(i);
        }
    }

    /// Joins neighbours of one kind that follow each other in `cuts` into larger convex outlines,
    /// so that what they are cut from falls into fewer pieces. No side moves by more than
    /// [`STRAIGHT_M`]. O(corners) joins, each O(corners of the two).
    pub(super) fn join(cuts: Vec<Self>) -> Vec<Self> {
        let mut out: Vec<Self> = Vec::with_capacity(cuts.len());
        for run in cuts.chunk_by(|a, b| a.what == b.what) {
            let mut shapes: Vec<Vec<[f64; 2]>> = run.iter().map(|cut| cut.outline.clone()).collect();
            let key = |p: [f64; 2], q: [f64; 2]| [p, q].map(|p| p.map(|m| (m * 1000.0).round() as i64));
            // Each side with the shape it belongs to.
            let mut sides = std::collections::HashMap::new();
            let mut line: Vec<usize> = (0..shapes.len()).rev().collect();
            for (at, shape) in shapes.iter().enumerate() {
                (0..shape.len()).for_each(|i| {
                    sides.insert(key(shape[i], shape[(i + 1) % shape.len()]), at);
                });
            }
            while let Some(at) = line.pop() {
                let mine = &shapes[at];
                let found = (0..mine.len()).find_map(|i| {
                    let [a, b] = [mine[i], mine[(i + 1) % mine.len()]];
                    let other = *sides.get(&key(b, a))?;
                    let theirs = &shapes[other];
                    let j = (0..theirs.len()).find(|&j| key(theirs[j], theirs[(j + 1) % theirs.len()]) == key(b, a))?;
                    let whole = (other != at).then(|| joined(mine, i, theirs, j))??;
                    Some((other, whole))
                });
                let Some((other, whole)) = found else { continue };
                for of in [at, other] {
                    let gone = std::mem::take(&mut shapes[of]);
                    (0..gone.len()).for_each(|i| {
                        let side = key(gone[i], gone[(i + 1) % gone.len()]);
                        if sides.get(&side) == Some(&of) {
                            sides.remove(&side);
                        }
                    });
                }
                (0..whole.len()).for_each(|i| {
                    sides.insert(key(whole[i], whole[(i + 1) % whole.len()]), at);
                });
                shapes[at] = whole;
                line.push(at);
            }
            let left = shapes.into_iter().filter(|shape| shape.len() > 2);
            out.extend(left.map(|outline| Self { what: run[0].what, bounds: bounds(&outline), outline }));
        }
        out
    }
}

/// A corner this near the line between its neighbours is left out of a joined outline, metres.
const STRAIGHT_M: f64 = 0.002;

// Two convex outlines joined at the side they share, side `i` of `a` and `j` of `b`; `None` when
// that is not convex.
fn joined(a: &[[f64; 2]], i: usize, b: &[[f64; 2]], j: usize) -> Option<Vec<[f64; 2]>> {
    let mut all: Vec<_> = (1..a.len()).map(|k| a[(i + k) % a.len()]).collect();
    all.extend((1..b.len()).map(|k| b[(j + k) % b.len()]));
    let mut k = 0;
    while k < all.len() && all.len() > 3 {
        let n = all.len();
        let [p, q, r] = [all[(k + n - 1) % n], all[k], all[(k + 1) % n]];
        let off = cross(p, q, r) / (r[0] - p[0]).hypot(r[1] - p[1]).max(1e-9);
        if off < -STRAIGHT_M {
            return None;
        }
        if off < STRAIGHT_M {
            all.remove(k);
            k = 0;
        } else {
            k += 1;
        }
    }
    Some(all)
}

fn cross(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn bounds(outline: &[[f64; 2]]) -> [f64; 4] {
    outline.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| {
        [b[0].min(p[0]), b[1].min(p[1]), b[2].max(p[0]), b[3].max(p[1])]
    })
}

/// Takes `cuts` out of the triangle `t`, the first that holds a point keeping it. `keep` gets
/// every convex piece with what it is, `None` for what no cut holds. O(cuts x pieces).
pub(super) fn carve(t: [P; 3], cuts: &[Cut], mut keep: impl FnMut(Option<u32>, &[P])) {
    let mut rest = Vec::new();
    let of = bounds(&t.map(|p| [p[0], p[2]]));
    for cut in cuts {
        let b = cut.bounds;
        if b[0] >= of[2] || b[1] >= of[3] || b[2] <= of[0] || b[3] <= of[1] {
            continue;
        }
        if rest.is_empty() { rest.push(t.to_vec()); }
        for whole in std::mem::take(&mut rest) {
            let mut piece = whole.clone();
            let mut outside = Vec::new();
            for i in 0..cut.outline.len() {
                let [a, b] = [cut.outline[i], cut.outline[(i + 1) % cut.outline.len()]];
                let (within, beyond) = split(piece, a, b);
                outside.extend(beyond);
                piece = within;
                if piece.is_empty() {
                    break;
                }
            }
            if piece.is_empty() {
                rest.push(whole);
            } else {
                keep(Some(cut.what), &piece);
                rest.extend(outside);
            }
        }
        rest.retain(|piece| piece.len() > 2);
        if rest.is_empty() {
            return;
        }
    }
    if rest.is_empty() { keep(None, &t); }
    rest.iter().for_each(|piece| keep(None, piece));
}

/// What of a convex piece is higher than `floor`.
pub(super) fn above(piece: &[P], floor: f64) -> Vec<P> {
    let mut out = Vec::new();
    for (i, p) in piece.iter().enumerate() {
        let q = piece[(i + 1) % piece.len()];
        if p[1] >= floor {
            out.push(*p);
        }
        if (p[1] - floor) * (q[1] - floor) < 0.0 {
            let t = (floor - p[1]) / (q[1] - p[1]);
            out.push(std::array::from_fn(|k| p[k] + (q[k] - p[k]) * t));
        }
    }
    out
}

// The parts of a convex piece on the left of the line from `a` to `b` and on its right; a part
// thinner than a tenth of a millimetre goes with the other.
fn split(piece: Vec<P>, a: [f64; 2], b: [f64; 2]) -> (Vec<P>, Option<Vec<P>>) {
    let long = (b[0] - a[0]).hypot(b[1] - a[1]);
    let distance = |p: &P| cross(a, b, [p[0], p[2]]) / long;
    if piece.iter().all(|p| distance(p) > -1e-4) {
        return (piece, None);
    }
    if piece.iter().all(|p| distance(p) < 1e-4) {
        return (Vec::new(), Some(piece));
    }
    let off: Vec<f64> = piece.iter().map(distance).collect();
    let [mut within, mut beyond] = [Vec::new(), Vec::new()];
    for i in 0..piece.len() {
        let j = (i + 1) % piece.len();
        if off[i] >= 0.0 {
            within.push(piece[i]);
        }
        if off[i] <= 0.0 {
            beyond.push(piece[i]);
        }
        if off[i] * off[j] < 0.0 {
            let t = off[i] / (off[i] - off[j]);
            let at = std::array::from_fn(|k| piece[i][k] + (piece[j][k] - piece[i][k]) * t);
            within.push(at);
            beyond.push(at);
        }
    }
    (within, Some(beyond))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn area(piece: &[P]) -> f64 {
        let flat = |p: P| [p[0], p[2]];
        (2..piece.len()).map(|i| cross(flat(piece[0]), flat(piece[i - 1]), flat(piece[i]))).sum::<f64>().abs() / 2.0
    }

    #[test]
    fn a_mesh_follows_its_lattice_and_is_coarse_where_that_is_flat() {
        let flat = vec![3.0; SIDE * SIDE];
        assert_eq!(triangles(&flat).len(), 2);
        // A pad half a metre up on a slope.
        let h: Vec<f32> = (0..SIDE * SIDE)
            .map(|k| {
                let (i, j) = (k % SIDE, k / SIDE);
                if (40..60).contains(&i) && (30..70).contains(&j) { 3.0 } else { i as f32 * 0.02 }
            })
            .collect();
        let mesh = triangles(&h);
        assert!(mesh.len() < CELLS * CELLS / 2, "{} triangles", mesh.len());
        let mut covered = 0.0;
        for t in &mesh {
            let p = t.map(|k| [(k % SIDE) as f64, f64::from(h[k]), (k / SIDE) as f64]);
            covered += area(&p);
            let twice = cross([p[0][0], p[0][2]], [p[1][0], p[1][2]], [p[2][0], p[2][2]]);
            for (k, &stands) in h.iter().enumerate() {
                let at = [(k % SIDE) as f64, (k / SIDE) as f64];
                let w: [f64; 3] = std::array::from_fn(|i| {
                    let [a, b] = [p[(i + 1) % 3], p[(i + 2) % 3]];
                    cross([a[0], a[2]], [b[0], b[2]], at) / twice
                });
                if w.iter().all(|&w| w >= 0.0) {
                    let y: f64 = (0..3).map(|i| w[i] * p[i][1]).sum();
                    assert!((y - f64::from(stands)).abs() < 0.05, "{at:?}: {y} for {stands}");
                }
            }
        }
        assert_eq!(covered, (CELLS * CELLS) as f64);
    }

    #[test]
    fn neighbours_join_where_that_is_convex() {
        // A strip of six triangles, then one along its whole side that would make a corner.
        let mut cuts = Vec::new();
        for x in [0.0, 1.0, 2.0] {
            Cut::of(1, &[[x, 0.0], [x + 1.0, 0.0], [x + 1.0, 1.0]], &mut cuts);
            Cut::of(1, &[[x, 0.0], [x + 1.0, 1.0], [x, 1.0]], &mut cuts);
        }
        Cut::of(1, &[[0.0, 1.0], [3.0, 1.0], [-1.0, 3.0]], &mut cuts);
        Cut::of(2, &[[3.0, 0.0], [4.0, 0.0], [4.0, 1.0], [3.0, 1.0]], &mut cuts);
        let all = Cut::join(cuts);
        assert_eq!(all.iter().map(|cut| cut.what).collect::<Vec<_>>(), [1, 1, 2]);
        let size = |cut: &Cut| area(&cut.outline.iter().map(|p| [p[0], 0.0, p[1]]).collect::<Vec<_>>());
        assert!((all[..2].iter().map(size).sum::<f64>() - 6.0).abs() < 1e-9 && (size(&all[2]) - 1.0).abs() < 1e-9);
        assert_eq!([0, 1, 2].map(|i| all[i].outline.len()), [4, 3, 4], "corners on a line stay");
    }

    #[test]
    fn a_cut_takes_its_own_area_and_the_first_wins() {
        // An L of 12 square metres with a needless corner, clockwise, and a square over its foot.
        let l = [[0.0, 0.0], [0.0, 4.0], [2.0, 4.0], [2.0, 2.0], [4.0, 2.0], [4.0, 1.0], [4.0, 0.0]];
        let mut cuts = Vec::new();
        Cut::of(1, &l, &mut cuts);
        Cut::of(2, &[[3.0, 0.0], [5.0, 0.0], [5.0, 2.0], [3.0, 2.0]], &mut cuts);
        let mut got = [0.0; 3];
        for t in [[[-1.0, 0.0, -1.0], [9.0, 10.0, -1.0], [-1.0, 0.0, 9.0]], [[9.0, 10.0, 9.0], [-1.0, 0.0, 9.0], [9.0, 10.0, -1.0]]] {
            carve(t, &cuts, |what, piece| {
                got[what.unwrap_or(0) as usize] += area(piece);
                assert!(piece.iter().all(|p| (p[1] - p[0] - 1.0).abs() < 1e-9), "off the slope");
            });
        }
        assert!((got[1] - 12.0).abs() < 1e-6 && (got[2] - 2.0).abs() < 1e-6, "{got:?}");
        assert!((got.iter().sum::<f64>() - 100.0).abs() < 1e-6, "{got:?}");
    }
}
