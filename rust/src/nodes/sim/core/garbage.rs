// SPDX-License-Identifier: GPL-3.0-or-later

//! The city's garbage (`docs/vehicles.md` "Garbage collection"): where each building's bins stand,
//! by [`crate::simulation::buildings::bins`], and which are full.
//!
//! A third of the bins is full at a time, each for one day of three, from the building and the
//! clock alone. What a truck emptied is remembered while the city is open and never saved; the
//! simulation reads none of it. A building's plan is kept until the building or its way changes.

use std::collections::{HashMap, VecDeque};

use godot::prelude::{Vector2, Vector3};

use super::SimCore;
use crate::assets::AnchorType;
use crate::nodes::simulation_node::vegetation_api::yard_plants;
use crate::simulation::buildings::allocator::{Building, LandKind, building_local_xz_pos};
use crate::simulation::buildings::bins::{BinKind, Household, Yard, place_bins};
use crate::simulation::network::graph::RegionGraph;
use crate::simulation::parcels::hash::mix;
use crate::simulation::zoning::ZoneType;

/// The building that takes the garbage.
const STATION: &str = "building.government.jateasema";
/// How long an emptied bin stays empty at least, and the share of days a bin is full: one of these.
const EMPTY_MIN: u64 = 1_440;
const DAYS: u64 = 3;
/// The ground may differ by this much under a row of bins.
const LEVEL_M: f32 = 0.2;
/// How near its middle a bin may stand to a way, a plant and a hedge's middle line.
const WAY_M: f32 = 0.7;
const PLANT_M: f32 = 0.45;
const HEDGE_M: f32 = 0.6;
/// A parked car and a lorry at a dock, round the line through their middle.
const CAR_M: (f32, f32) = (2.2, 1.3);
const LORRY_M: (f32, f32) = (5.5, 2.0);
/// Plants are looked for in a square of at most this side about the middle of the land, and of
/// this side by the street for a house, whose bins stand nowhere else.
const PLANTS_M: f32 = 96.0;
const HOUSE_PLANTS_M: f32 = 40.0;
/// The most buildings waiting for a plan; those left out are asked for again.
const MOST_WANTED: usize = 512;
/// How far into a yard a drive is kept free.
const DRIVE_M: f32 = 9.0;
/// Homes in a building of low density that still make it a house.
const HOUSE_HOMES: u32 = 2;

/// A bin or shed on the ground.
#[derive(Clone, Copy, Debug)]
pub(crate) struct StandingBin {
    pub(crate) kind: BinKind,
    pub(crate) at: Vector3,
    pub(crate) yaw: f32,
}

/// Where a building's bins stand, and what it was planned from.
struct Plan {
    stamp: u64,
    kerb: Vector3,
    bins: Vec<StandingBin>,
}

/// The plans of the buildings looked at, and when their bins were emptied, by [`key_of`].
#[derive(Default)]
pub(crate) struct GarbageBook {
    plans: HashMap<i64, Plan>,
    // By building and place in its plan: the minute since the first day.
    emptied: HashMap<(i64, usize), u64>,
    // The keys and places of the buildings somebody asked for that have no plan.
    wanted: VecDeque<(i64, Vector2)>,
}

/// A building's number for as long as it stands, positive: its index moves, its place does not.
pub(crate) fn key_of(building: &Building) -> i64 {
    let (x, z) = (building.center_x.to_bits(), building.center_y.to_bits());
    (mix(mix(u64::from(x)) ^ u64::from(z)) >> 1) as i64
}

impl SimCore {
    /// The indices of the buildings with their middle in the square from `low` to `high`.
    /// O(buildings of the 512 m chunks it touches).
    pub(crate) fn buildings_in(&self, low: Vector2, high: Vector2) -> Vec<usize> {
        let chunk = |p: Vector2| RegionGraph::get_chunk_coords(Vector3::new(p.x, 0.0, p.y));
        let (from, to) = (chunk(low), chunk(high));
        let mut found = Vec::new();
        for x in from.0..=to.0 {
            for z in from.1..=to.1 {
                let indices = self.allocator.building_chunks.get(&(x, z));
                found.extend(indices.into_iter().flatten().copied().filter(|&i| {
                    let b = &self.allocator.buildings[i];
                    (low.x..high.x).contains(&b.center_x) && (low.y..high.y).contains(&b.center_y)
                }));
            }
        }
        found.sort_unstable();
        found
    }

    /// Where the kerb and the bins of building `i` are, the bins empty where it has none. Planned
    /// anew when something it was planned from changed.
    pub(crate) fn garbage_of(&mut self, i: usize) -> (i64, Vector3, &[StandingBin]) {
        let key = key_of(&self.allocator.buildings[i]);
        let stamp = self.garbage_stamp(i);
        if self.garbage.plans.get(&key).is_none_or(|plan| plan.stamp != stamp) {
            let (kerb, bins) = plan(self, i).unwrap_or_default();
            self.garbage.plans.insert(key, Plan { stamp, kerb, bins });
        }
        let plan = &self.garbage.plans[&key];
        (key, plan.kerb, &plan.bins)
    }

    /// Whether building `i` has a plan that still holds, so that [`Self::garbage_of`] is O(1). One
    /// without gets it from [`Self::plan_wanted_garbage`] soon.
    pub(crate) fn garbage_is_planned(&mut self, i: usize) -> bool {
        let building = &self.allocator.buildings[i];
        let (key, at) = (key_of(building), Vector2::new(building.center_x, building.center_y));
        if (self.garbage.plans.get(&key)).is_some_and(|plan| plan.stamp == self.garbage_stamp(i)) {
            return true;
        }
        let wanted = &mut self.garbage.wanted;
        if wanted.len() < MOST_WANTED && !wanted.contains(&(key, at)) {
            wanted.push_back((key, at));
        }
        false
    }

    /// Plans the bins of the building asked for first, on the simulation's thread, as it takes
    /// some milliseconds.
    pub(super) fn plan_wanted_garbage(&mut self) {
        let Some((key, at)) = self.garbage.wanted.pop_front() else {
            return;
        };
        self.prepare_site_queries();
        let near = Vector2::splat(0.5);
        let found = (self.buildings_in(at - near, at + near).into_iter())
            .find(|&i| key_of(&self.allocator.buildings[i]) == key);
        if let Some(i) = found {
            self.garbage_of(i);
        }
    }

    // Changes when the plan of building `i` may.
    fn garbage_stamp(&self, i: usize) -> u64 {
        let building = &self.allocator.buildings[i];
        let mut stamp = u64::from(building.build_generation)
            ^ (u64::from(building.is_under_construction()) << 40);
        let mut add = |bits: u32| stamp = mix(stamp ^ u64::from(bits));
        if let Some(site) = self.allocator.building_sites.get(i) {
            for p in &site.lot_footprint_world {
                add(p.x.to_bits());
                add(p.y.to_bits());
            }
            add(site.surfaces.len() as u32);
        }
        if let Some(entrance) = self.allocator.entrances.get(i) {
            add(entrance.curb_pos.x.to_bits());
            add(entrance.curb_pos.y.to_bits());
        }
        add(self.allocator.walk_ways.way(i).len() as u32);
        stamp
    }

    /// Whether bin `place` of the plan of the building of `key` is full now.
    pub(crate) fn bin_is_full(&self, key: i64, place: usize) -> bool {
        let now = self.minutes();
        let draw = mix(key as u64 ^ (0x100 + place as u64));
        // Not all at midnight: each at its own hour.
        let day = (now + (draw / DAYS) % EMPTY_MIN) / EMPTY_MIN;
        (day + draw % DAYS).is_multiple_of(DAYS)
            && (self.garbage.emptied.get(&(key, place))).is_none_or(|&at| now >= at + EMPTY_MIN)
    }

    /// Whether bin `place` of the building of `key` has been full for `min_minutes` or longer.
    pub(crate) fn bin_is_left(&self, key: i64, place: usize, min_minutes: u64) -> bool {
        let draw = mix(key as u64 ^ (0x100 + place as u64));
        let since = (self.minutes() + (draw / DAYS) % EMPTY_MIN) % EMPTY_MIN;
        since >= min_minutes && self.bin_is_full(key, place)
    }

    /// Empties bin `place` of the building of `key`.
    pub(crate) fn empty_bin(&mut self, key: i64, place: usize) {
        let now = self.minutes();
        // Those that may be full again are forgotten.
        if self.garbage.emptied.len() >= 4_096 {
            self.garbage.emptied.retain(|_, at| now < *at + EMPTY_MIN);
        }
        self.garbage.emptied.insert((key, place), now);
    }

    fn minutes(&self) -> u64 {
        u64::from(self.time.day_index) * 1_440 + u64::from(self.time.minute_of_day)
    }

    /// The indices of the city's waste stations. O(buildings).
    pub(crate) fn waste_stations(&self) -> impl Iterator<Item = usize> + '_ {
        (self.allocator.buildings.iter().enumerate())
            .filter(|(_, b)| !b.is_under_construction() && b.asset_id.ends_with(STATION))
            .map(|(i, _)| i)
    }
}

// Who lives or works in building `i`, or `None` for one without bins.
fn household(core: &SimCore, i: usize) -> Option<Household> {
    let building = &core.allocator.buildings[i];
    if building.is_under_construction() {
        return None;
    }
    let entry = core.allocator.registry.get(&building.asset_id)?;
    let data = entry.manifest.building.as_ref()?;
    match building.zone_type {
        ZoneType::Residential if data.density.as_deref() == Some("high") => Some(Household::Flats),
        ZoneType::Residential if data.household_capacity.unwrap_or(1) <= HOUSE_HOMES => {
            Some(Household::House)
        }
        ZoneType::Residential => Some(Household::Row),
        ZoneType::None => None,
        _ => Some(Household::Business),
    }
}

// The bins of building `i` where it stands now. O(its plants + `place_bins`).
fn plan(core: &SimCore, i: usize) -> Option<(Vector3, Vec<StandingBin>)> {
    let who = household(core, i)?;
    let building = &core.allocator.buildings[i];
    let client = core.allocator.building_sites.get(i)?;
    let entrance = core.allocator.entrances.get(i)?;
    if entrance.edge_idx == usize::MAX {
        return None;
    }
    let land: Vec<Vector2> = match building.parcel_id.kind() {
        LandKind::Built(id) => (core.parcels.built().get(id)?.polygon.iter())
            .map(|p| Vector2::new(p[0] as f32, p[1] as f32) * 0.001)
            .collect(),
        _ => client.lot_footprint_world.to_vec(),
    };
    let straight = [entrance.door_pos, entrance.curb_pos];
    let paved = core.allocator.walk_ways.way(i);
    let way = if paved.len() > 1 { paved } else { &straight };
    let mut keep_off: Vec<_> = way.windows(2).map(|p| (p[0], p[1], WAY_M)).collect();
    if let Some(site) = core.allocator.site_of(i) {
        let front = site.asset.manifest.building_frontage_forward();
        for anchor in site.anchors.iter() {
            let ([x, y, z], [fx, _, fz]) = (anchor.position, anchor.forward);
            let at = |ahead: f32| {
                building_local_xz_pos(building, [x + fx * ahead, y, z + fz * ahead], front)
            };
            let (from, to, round) = match anchor.anchor_type {
                AnchorType::Parking => (-CAR_M.0, CAR_M.0, CAR_M.1),
                AnchorType::LoadingBay | AnchorType::AmbulanceBay => {
                    (-LORRY_M.0, LORRY_M.0, LORRY_M.1)
                }
                AnchorType::LoadingDoor => (0.0, 2.0 * LORRY_M.0, LORRY_M.1),
                AnchorType::Entrance | AnchorType::ServiceDoor => (0.0, 2.0, 1.0),
                // A house's drive is paved, and paving is left free there.
                AnchorType::Driveway if who != Household::House => {
                    (0.0, DRIVE_M, anchor.width_m.unwrap_or(3.0) * 0.5 + 0.3)
                }
                AnchorType::Driveway | AnchorType::Helipad => continue,
            };
            keep_off.push((at(from), at(to), round));
        }
    }
    let (low, high) = land.iter().fold(
        (Vector2::splat(f32::MAX), Vector2::splat(f32::MIN)),
        |(low, high), &p| (low.coord_min(p), high.coord_max(p)),
    );
    let span = (high.x - low.x).max(high.y - low.y).min(PLANTS_M);
    let plants = if who == Household::House {
        let middle = *way.last()? - client.front_dir * (HOUSE_PLANTS_M * 0.4);
        yard_plants(core, middle - Vector2::splat(HOUSE_PLANTS_M * 0.5), HOUSE_PLANTS_M)
    } else {
        yard_plants(core, (low + high - Vector2::splat(span)) * 0.5, span)
    };
    keep_off.extend(plants.stems.iter().map(|&at| (at, at, PLANT_M)));
    keep_off.extend(plants.hedges.iter().map(|&(a, b)| (a, b, HEDGE_M)));
    let yard = Yard {
        land: &land,
        paving: client.surfaces.iter().map(|s| &s.vertices_world[..]).collect(),
        walls: client.yard_walls().collect(),
        keep_off,
        kerb: *way.last()?,
        out: client.front_dir.try_normalized()?,
    };
    let height = |at: Vector2| core.get_world_surface_height_internal(at);
    let key = key_of(building) as u64;
    let bins = place_bins(&yard, who, key, |quad| {
        if quad.iter().any(|&p| core.lot_fences.clearance.covers_point(p)) {
            return false;
        }
        let heights = quad.map(height);
        let (low, high) = (heights.iter()).fold((f32::MAX, f32::MIN), |(a, b), &h| (a.min(h), b.max(h)));
        high - low <= LEVEL_M
    });
    if bins.is_empty() {
        return None;
    }
    // The bins of a shed stand on its floor.
    let floor = (bins[0].kind == BinKind::Shed).then(|| height(bins[0].at));
    let standing = (bins.into_iter())
        .map(|bin| {
            let y = floor.unwrap_or_else(|| height(bin.at));
            StandingBin {
                kind: bin.kind,
                at: Vector3::new(bin.at.x, y, bin.at.y),
                yaw: bin.yaw,
            }
        })
        .collect();
    let kerb = *way.last()?;
    Some((Vector3::new(kerb.x, height(kerb), kerb.y), standing))
}
