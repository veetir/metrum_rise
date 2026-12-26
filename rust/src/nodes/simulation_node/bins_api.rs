// SPDX-License-Identifier: GPL-3.0-or-later

//! The garbage bins of the city as the game draws and empties them (`docs/vehicles.md` "Garbage
//! collection"); the rules are in [`crate::nodes::sim::core::garbage`].
//!
//! Every call answers `false` while the simulation thread holds the core.

use super::taxi_api::{PAVEMENT_REACH_M, nearest_road, place_by_road};
use super::*;
use crate::simulation::buildings::allocator::building_local_xz_pos;
use crate::simulation::buildings::bins::BinKind;

/// In the waste station's own frame: the lane in through its gate, the weighbridge, where a truck turns, and where
/// it tips with its nose along +X.
const STATION_WAY: [[f32; 3]; 5] = [
    [5.1, 0.0, 45.0],
    [5.1, 0.0, 25.5],
    [15.0, 0.0, 7.0],
    [-20.2, 0.0, 7.0],
    [-2.3, 0.0, 45.0],
];

#[godot_api(secondary)]
impl SimulationNode {
    /// The bins of the buildings whose middle lies in the square of `side_m` from `corner`:
    /// `bins`, five floats each: x, y, z, the turn (0 has the front along +Z) and the kind
    /// ([`BinKind`]); and `whole`, whether all are planned: the simulation plans the others one
    /// after the other, for a later call. `O(buildings of the chunks it touches)`.
    #[func]
    pub fn get_garbage_bins(&self, corner: Vector2, side_m: f32) -> Variant {
        let Some(mut core) = self.try_lock_core() else {
            return false.to_variant();
        };
        core.prepare_site_queries();
        let mut rows = Vec::new();
        let whole = each_planned(&mut core, corner, corner + Vector2::splat(side_m), |core, i| {
            for bin in core.garbage_of(i).2 {
                rows.extend([bin.at.x, bin.at.y, bin.at.z, bin.yaw, bin.kind as u8 as f32]);
            }
        });
        vdict! { "bins": PackedFloat32Array::from(rows), "whole": whole }.to_variant()
    }

    /// The buildings within `radius_m` of `near` with a full bin, nearest first and at most `most`:
    /// `key` (the same for as long as it stands), `kerb` (where its way meets the street), `stop`
    /// (the lane beside it), `shed` (whether the bins stand in one) and `bins`, the full ones, six
    /// floats each: x, y, z, turn, kind and the place to give to [`Self::empty_garbage_bin`].
    /// Buildings no call has planned yet may be missing.
    #[func]
    pub fn get_full_bins(&self, near: Vector3, radius_m: f32, most: i64) -> Variant {
        let Some(mut core) = self.try_lock_core() else {
            return false.to_variant();
        };
        core.prepare_site_queries();
        let near = Vector2::new(near.x, near.z);
        let reach = Vector2::splat(radius_m);
        let mut found: Vec<(f32, usize)> = Vec::new();
        each_planned(&mut core, near - reach, near + reach, |core, i| {
            let (key, kerb, bins) = core.garbage_of(i);
            let (far, count) = (near.distance_to(Vector2::new(kerb.x, kerb.z)), bins.len());
            if far <= radius_m && (0..count).any(|k| core.bin_is_full(key, k)) {
                found.push((far, i));
            }
        });
        found.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut out = Array::<VarDictionary>::new();
        for (_, i) in found {
            if out.len() >= usize::try_from(most).unwrap_or(0) {
                break;
            }
            let (key, kerb, bins) = core.garbage_of(i);
            let bins = bins.to_vec();
            let Some(road) = nearest_road(&core.region_graph, kerb, PAVEMENT_REACH_M) else {
                continue;
            };
            let mut rows = Vec::new();
            for (k, bin) in bins.iter().enumerate() {
                if bin.kind != BinKind::Shed && core.bin_is_full(key, k) {
                    let kind = bin.kind as u8 as f32;
                    rows.extend([bin.at.x, bin.at.y, bin.at.z, bin.yaw, kind, k as f32]);
                }
            }
            if rows.is_empty() {
                continue;
            }
            let aside = Vector3::new(kerb.x - road.at.x, 0.0, kerb.z - road.at.z);
            let aside = aside.try_normalized().unwrap_or(Vector3::ZERO);
            let shed = bins[0].kind == BinKind::Shed;
            out.push(&vdict! {
                "key": key,
                "kerb": kerb,
                "stop": road.at + aside * (road.edge.width * 0.25),
                "shed": shed,
                "shed_at": if shed { Vector4::new(bins[0].at.x, bins[0].at.y, bins[0].at.z, bins[0].yaw) } else { Vector4::ZERO },
                "bins": PackedFloat32Array::from(rows),
            });
        }
        out.to_variant()
    }

    /// Empties the bin at `place` of the building of `key`, for one day of the game at least.
    /// `false` when it could not be done now.
    #[func]
    pub fn empty_garbage_bin(&self, key: i64, place: i64) -> bool {
        let Some(mut core) = self.try_lock_core() else {
            return false;
        };
        core.empty_bin(key, usize::try_from(place).unwrap_or(usize::MAX));
        true
    }

    /// The waste station nearest `near` that can be driven to: `id`, `way`, `place` and `stop` as
    /// [`Self::get_delivery_places`] gives them, and `yard`, the points of `STATION_WAY` on its
    /// ground; empty in a city without one. `O(buildings)`, for when the player asks.
    #[func]
    pub fn get_nearest_waste_station(&self, near: Vector3) -> Variant {
        let Some(mut core) = self.try_lock_core() else {
            return false.to_variant();
        };
        core.prepare_site_queries();
        let near = Vector2::new(near.x, near.z);
        let far = |i: usize| {
            let b = &core.allocator.buildings[i];
            near.distance_to(Vector2::new(b.center_x, b.center_y))
        };
        let mut found: Vec<(f32, usize)> = core.waste_stations().map(|i| (far(i), i)).collect();
        found.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        (found.into_iter())
            .find_map(|(_, i)| {
                let mut place = place_by_road(&core, i, "waste")?;
                let building = &core.allocator.buildings[i];
                let entry = core.allocator.registry.get(&building.asset_id)?;
                let front = entry.manifest.building_frontage_forward();
                let yard = STATION_WAY.map(|local| {
                    let at = building_local_xz_pos(building, local, front);
                    Vector3::new(at.x, core.get_world_surface_height_internal(at), at.y)
                });
                place.set("yard", PackedVector3Array::from(yard));
                Some(place)
            })
            .unwrap_or_default()
            .to_variant()
    }
}

// Calls `visit` for each building in the square whose bins are planned; whether that was all.
fn each_planned(
    core: &mut SimCore,
    low: Vector2,
    high: Vector2,
    mut visit: impl FnMut(&mut SimCore, usize),
) -> bool {
    let mut whole = true;
    for i in core.buildings_in(low, high) {
        if core.garbage_is_planned(i) {
            visit(core, i);
        } else {
            whole = false;
        }
    }
    whole
}
