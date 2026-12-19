// SPDX-License-Identifier: GPL-3.0-or-later

//! Exposed slabs in a patch's land-cover snapshot. Coordinates stay world locked.

use super::*;
use crate::simulation::vegetation::value_noise;

struct Profile {
    spacing: f32,
    roundness: f32,
    relief: f32,
    scarp: f32,
}

const LAKE: Profile = Profile {
    spacing: 10.5,
    roundness: 0.62,
    relief: 1.65,
    scarp: 0.32,
};

// Distance inside a joint set, with a steep lee edge and a longer polished back.
fn rib(t: f32, lee: f32) -> f32 {
    let f = t - t.floor();
    let x = (f / lee).min((1.0 - f) / (1.0 - lee));
    x * (2.0 - x)
}

pub(super) fn rise(p: Vector2, exposure: f32) -> f32 {
    if exposure < 0.085 {
        return -0.45;
    }
    let u = p.x * 0.868 + p.y * 0.497;
    let v = p.y * 0.868 - p.x * 0.497;
    let fold = value_noise(u / 23.0, v / 17.0, 831);
    let breakage = value_noise(u / 6.0, v / 3.0, 931);
    let a = rib(
        (v + 7.0 * fold + 0.65 * breakage) / LAKE.spacing,
        LAKE.scarp,
    );
    let b = rib((u + 0.31 * v + 4.0 * fold) / (LAKE.spacing * 1.93), 0.45);
    let dome = a * (0.53 + 0.47 * b);
    let crest = dome + (1.0 - LAKE.roundness) * dome * (1.0 - dome);
    let edge = (exposure * 2.45 + breakage * 0.48 - 0.92).clamp(-0.45, 1.0);
    (LAKE.relief * (0.12 + crest * (0.48 + 0.61 * fold) + 0.16 * breakage) * edge.max(0.0)
        + edge.min(0.0)
        - 0.34
        + 0.14 * breakage)
        .max(-0.45)
}

#[derive(Default, Debug, PartialEq)]
pub(super) struct Slabs {
    positions: Vec<Vector3>,
    // Signed rise for distance retreat and height relative to the nearest wet sample.
    heights: Vec<Vector2>,
    near: Vec<i32>,
    far: Vec<i32>,
}

fn natural(class: GroundClass, road: bool, occupied: bool) -> bool {
    matches!(class, GroundClass::Natural) && !road && !occupied
}

impl Slabs {
    pub(super) fn publish(&self, data: &mut VarDictionary) {
        if !self.near.is_empty() {
            data.set("slabs", PackedVector3Array::from(self.positions.as_slice()));
            data.set(
                "slab_heights",
                PackedVector2Array::from(self.heights.as_slice()),
            );
            data.set("slab_near", PackedInt32Array::from(self.near.as_slice()));
            data.set("slab_far", PackedInt32Array::from(self.far.as_slice()));
        }
    }

    // One cheap field rejection per 8 m cell, then a metre lattice only over exposure.
    // Tile border samples are repeated so adjacent jobs need no neighbour mesh.
    pub(super) fn build(world: &impl VegetationWorld, origin: Vector2, span: f32) -> Self {
        let map = world.biome_map();
        let mut mesh = Self::default();
        let exposure = |p: Vector2| map.exposure_at(p.x, p.y);
        world.with_surface(|surface, scratch| {
            for j in 0..(span / 8.0) as i32 {
                for i in 0..(span / 8.0) as i32 {
                    let tile = origin + Vector2::new(i as f32, j as f32) * 8.0;
                    let at = |x: i32, z: i32| tile + Vector2::new(x as f32, z as f32);
                    if [at(0, 0), at(8, 0), at(0, 8), at(8, 8)]
                        .into_iter()
                        .all(|p| exposure(p) < 0.085)
                    {
                        continue;
                    }
                    surface.gather_near(
                        (tile.x + 4.0).into(),
                        (tile.y + 4.0).into(),
                        18.0,
                        scratch,
                    );
                    let mut lake = f32::NEG_INFINITY;
                    for z in -1..=2 {
                        for x in -1..=2 {
                            let p = at(x * 8, z * 8);
                            let depth = world.water_depth(p);
                            if depth > 0.001 {
                                lake = lake.max(
                                    depth
                                        + surface.ground_height_near(
                                            p.x.into(),
                                            p.y.into(),
                                            scratch,
                                        ) as f32,
                                );
                            }
                        }
                    }
                    let base = mesh.positions.len() as i32;
                    let mut open = [true; 81];
                    for z in 0..=8 {
                        for x in 0..=8 {
                            let p = at(x, z);
                            let px = p.x.into();
                            let pz = p.y.into();
                            let ground = surface.ground_height_near(px, pz, scratch) as f32;
                            let free = natural(
                                surface.mask_near(px, pz, scratch),
                                world.roadbed().exposed_piece_at(p.x, p.y).is_some(),
                                world.field_covers(p)
                                    || world.blocks_yard_plant(p)
                                    || world.in_yard_planting(p),
                            );
                            open[(9 * z + x) as usize] = free;
                            let h = if free { rise(p, exposure(p)) } else { -0.45 };
                            mesh.positions.push(Vector3::new(p.x, ground + h, p.y));
                            mesh.heights
                                .push(Vector2::new(h, (ground + h - lake).clamp(-10.0, 10.0)));
                        }
                    }
                    for (step, indices) in [(1, &mut mesh.near), (2, &mut mesh.far)] {
                        for z in (0..8).step_by(step) {
                            for x in (0..8).step_by(step) {
                                let k = 9 * z + x;
                                if !(0..=step)
                                    .all(|r| open[k + 9 * r..=k + 9 * r + step].iter().all(|&b| b))
                                {
                                    continue;
                                }
                                let [a, b, c, d] = [k, k + step, k + 9 * step, k + 10 * step]
                                    .map(|n| base + n as i32);
                                if [a, b, c, d]
                                    .iter()
                                    .any(|&n| mesh.heights[n as usize].x > 0.0)
                                {
                                    indices.extend([a, b, c, b, d, c]);
                                }
                            }
                        }
                    }
                    if mesh.near.last().is_none_or(|&n| n < base) {
                        mesh.positions.truncate(base as usize);
                        mesh.heights.truncate(base as usize);
                    }
                }
            }
        });
        mesh
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bedrock_yields_to_engineered_ground() {
        assert!(natural(GroundClass::Natural, false, false));
        for class in [GroundClass::Road, GroundClass::Pad, GroundClass::Graded] {
            assert!(!natural(class, false, false));
        }
        assert!(!natural(GroundClass::Natural, true, false));
        assert!(!natural(GroundClass::Natural, false, true));
    }

    #[test]
    fn bedrock_rebuild_is_repeatable() {
        let mut core = super::super::tests::core();
        core.biome_map = std::sync::Arc::new(
            crate::simulation::biome::BiomeMap::from_world_config(&core.config),
        );
        prepare_sites(&mut core);
        let build = |core: &SimCore| Slabs::build(core, Vector2::ZERO, 32.0);
        let before = build(&core);
        let map = core.biome_map.clone();
        let (w, h) = map.grid_dimensions();
        std::sync::Arc::make_mut(&mut core.biome_map)
            .replace_exposure_from_dense(&vec![255; w * h])
            .unwrap();
        let exposed = build(&core);
        assert!(!exposed.near.is_empty());
        assert_eq!(build(&core), exposed);
        super::super::tests::commit_vegetation_test_road(
            &mut core,
            [
                Vector3::new(-80.0, 400.0, 16.0),
                Vector3::new(80.0, 400.0, 16.0),
            ],
        );
        let cut = build(&core);
        assert!(cut.near.len() < exposed.near.len());
        assert!(
            cut.near
                .iter()
                .chain(&cut.far)
                .all(|&i| (cut.positions[i as usize].z - 16.0).abs() > 2.0)
        );
        assert!(core.undo_action_internal());
        core.precompute_road_mesh_data();
        assert_eq!(build(&core), exposed);
        core.biome_map = map;
        assert_eq!(build(&core), before);
    }
}
