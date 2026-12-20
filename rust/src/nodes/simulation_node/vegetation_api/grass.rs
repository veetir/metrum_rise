// SPDX-License-Identifier: GPL-3.0-or-later

//! Grass maintenance from saved paint, occupied lots and exposed road bands.

use super::{VegetationWorld, bedrock::cut, land_cover, world::VegetationPatchInputs};
use crate::simulation::biome::Biome;
use crate::simulation::network::roadbed::RoadVec2;
use godot::prelude::Vector2;
use rayon::prelude::*;

// Four two-metre samples per crown texel, including its shared patch border.
const N: usize = 4;
const STEP: f32 = land_cover::TEXEL_M / N as f32;
const STRIP: f64 = 2.0;

pub(super) fn bake(world: &VegetationPatchInputs, origin: Vector2, span: f32) -> Vec<u8> {
    let (first, end) = land_cover::texel_span(origin, span);
    let width = (end.x - first.x) as usize;
    let height = (end.y - first.y) as usize;
    let low = first * land_cover::TEXEL_M;
    let high = end * land_cover::TEXEL_M;
    let map = world.biome_map();
    let centre = (low + high) * 0.5;
    let radius = (high.x - low.x).max(high.y - low.y) * 0.5;
    let painted = map
        .sample_range((centre.x, centre.y), radius + land_cover::TEXEL_M)
        .is_some_and(|(xs, mut zs)| {
            zs.any(|z| {
                xs.clone()
                    .any(|x| map.class_at_sample(x, z).grass_care()[0] > 0)
            })
        });
    let lots: Vec<_> = world.grass_lots().collect();
    let roads = world.roadbed();
    let paved = roads.any_exposed_top_triangle_points_in_bounds(
        [
            low.x as f64 - STRIP,
            low.y as f64 - STRIP,
            high.x as f64 + STRIP,
            high.y as f64 + STRIP,
        ],
        |_| true,
    );
    if !painted && lots.is_empty() && !paved {
        return Vec::new();
    }
    let buckets = cut::buckets(low, width.max(height), &lots);
    let stride = width * N * 2;
    let mut field = vec![0; stride * height * N];
    crate::thread_pools::install(|| {
        field
            .par_chunks_mut(stride * N)
            .enumerate()
            .for_each(|(z, rows)| {
                for x in 0..width {
                    let corner = low + Vector2::new(x as f32, z as f32) * land_cover::TEXEL_M;
                    let nearby = buckets.get(z * width.max(height) + x);
                    let road = paved
                        && roads.any_exposed_band_near_disc(
                            RoadVec2::new(corner.x as f64 + 4.0, corner.y as f64 + 4.0),
                            STRIP + 6.0,
                            |_| true,
                        );
                    for j in 0..N {
                        for i in 0..N {
                            let p = corner
                                + (Vector2::new(i as f32, j as f32) + Vector2::splat(0.5)) * STEP;
                            let mut care = if painted {
                                let site = map.biome_at(p.x, p.y);
                                let a = site.primary.grass_care();
                                let b = site.secondary.grass_care();
                                // Compress the native ramp for a short mown edge.
                                let t = ((site.blend - 0.25) * 2.0).max(0.0);
                                std::array::from_fn(|k| {
                                    let start = f32::from(a[k]);
                                    (start + (f32::from(b[k]) - start) * t).round() as u8
                                })
                            } else {
                                Biome::Meadow.grass_care()
                            };
                            if care[0] == 0
                                && (nearby.is_some_and(|lots| {
                                    lots.iter().any(|&lot| cut::contains(lot, p))
                                }) || (road
                                    && roads.any_exposed_band_near_disc(
                                        RoadVec2::new(p.x.into(), p.y.into()),
                                        STRIP,
                                        |_| true,
                                    )))
                            {
                                care = Biome::Lawn.grass_care();
                            }
                            let k = j * stride + 2 * (x * N + i);
                            rows[k..k + 2].copy_from_slice(&care);
                        }
                    }
                }
            });
    });
    field
}

#[cfg(test)]
mod tests {
    use super::super::tests::{commit_vegetation_test_road, core};
    use super::*;
    use godot::prelude::Vector3;

    #[test]
    fn grass_care_rebuilds_after_strokes_roads_and_undo() {
        let mut core = core();
        core.precompute_road_mesh_data();
        let origin = Vector2::splat(-32.0);
        let build = |core: &mut crate::nodes::sim::core::SimCore| {
            let inputs = VegetationPatchInputs::take(core, origin, 64.0).unwrap();
            bake(&inputs, origin, 64.0)
        };
        let before = build(&mut core);
        core.paint_biome_internal(Vector2::ZERO, 16.0, Biome::Lawn as u8, 0)
            .unwrap();
        let lawn = build(&mut core);
        assert!(lawn.as_chunks::<2>().0.contains(&Biome::Lawn.grass_care()));
        assert_eq!(lawn, build(&mut core));
        assert!(core.undo_action_internal());
        assert_eq!(before, build(&mut core));
        commit_vegetation_test_road(
            &mut core,
            [
                Vector3::new(-90.0, 400.0, 0.0),
                Vector3::new(90.0, 400.0, 0.0),
            ],
        );
        core.precompute_road_mesh_data();
        let verge = build(&mut core);
        assert!(verge.as_chunks::<2>().0.contains(&Biome::Lawn.grass_care()));
        assert!(
            verge
                .as_chunks::<2>()
                .0
                .contains(&Biome::Meadow.grass_care())
        );
        assert!(core.undo_action_internal());
        core.precompute_road_mesh_data();
        assert_eq!(before, build(&mut core));
    }
}
