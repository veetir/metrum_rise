// SPDX-License-Identifier: GPL-3.0-or-later

//! What the web version draws of a city besides its movers, in pieces: the land, the roads'
//! chunks, the graded ground with its paving and lawns, buildings, yards and plants. Whatever
//! changes becomes due again, and [`Pieces::next`] makes one due piece a call, the nearest to the
//! camera first. Reading them changes nothing that the simulation reads.

use super::super::core::{GradedEdit, SimCore, SurfaceView};
use super::industry;
use super::ground::{CELLS, Cut, P, SIDE, STEP_M, above, carve, triangles};
use super::zoning;
use crate::assets::SiteSurfaceMaterial;
use crate::nodes::sim::render::chimney_smoke::ChimneySmoke;
use crate::nodes::sim::render::paint_mask::{ChunkParcels, draw_epochs, parcels_in_chunk, parcels_revision};
use crate::nodes::sim::render::street_lights::{LIGHT_POINTS, lamp_profile};
use crate::nodes::sim::render::stream::layers::parked::fences::fence_catalogue;
use crate::nodes::simulation_node::vegetation_api::{decorative_tree_patch, yard_hedges};
use crate::simulation::buildings::allocator::{BuildingAllocator, LandKind};
use crate::simulation::buildings::allocator::edging::{FLAG_END_LOW, FLAG_START_LOW, KERB_WIDTH_M, FLUSH_WIDTH_M, KIND_FLUSH, KIND_KERB};
use crate::simulation::buildings::allocator::entrance::building_local_xz_basis;
use crate::simulation::buildings::lot_rows::RowsChunk;
use crate::simulation::network::graph::PARKING_LANE_WIDTH_M;
use crate::simulation::parking::{ParkedPublication, ParkedUpdate};
use crate::simulation::network::render::NetworkMeshData;
use crate::simulation::network::render::road::road_signs::sign_slide_m;
use crate::simulation::network::roadbed::{COLLAR_HEIGHT_M, PieceId, RoadbedSystem, SurfaceChunkKey};
use crate::simulation::terrain::graded::{
    Level, PatchTilesScratch, SelectScratch, TILE_M, TileKey, TilePayload, bake_tiles, graded_tiles_in_rect,
};
use crate::simulation::terrain::render_frame_centre;
use godot::prelude::{Color, Vector2, Vector3};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// What a piece holds; its numbers are the page's (`src/sim/pieces.ts` there).
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    /// The land before roads and buildings, once a load.
    Land = 0,
    /// The names of building models, of cars and of people, once a load and as models come.
    Names = 1,
    /// Every building.
    Buildings = 2,
    /// A chunk of the roads.
    Roads = 3,
    /// A 64 m square of the graded ground.
    Ground = 4,
    /// The kerbs and painted bays of the yards in a 512 m square.
    Yards = 5,
    /// The plants of a [`GROVE_M`] square.
    Plants = 6,
    /// Fences, garden props and graves in a 512 m square.
    Things = 7,
    /// The parked cars of a 512 m square.
    Parked = 8,
    /// The parcels and the zoned kerbs of a 512 m square.
    Plots = 9,
    /// The land of one of the game's terrain patches after it was shaped or painted.
    Shape = 10,
    /// The poles and signs of a road chunk after clearing entrances.
    Roadside = 11,
    /// The fields, pits and peat fields.
    Worked = 12,
    /// The bare compartments of the forest areas.
    Felled = 13,
    /// Where coal and peat lie, once a load.
    Deposits = 14,
    /// The chimneys that can smoke in a 512 m square, a row each (`render/chimney_smoke.rs`).
    Smoke = 15,
}

/// Side of a square of plants, metres.
const GROVE_M: f64 = 128.0;
/// Side of a square of yard rows, of parked cars and of parcels, metres.
const YARD_M: f64 = 512.0;

type Key = (Kind, i32, i32);

/// A piece as the page reads it: words of four bytes. An empty one takes the piece away.
#[derive(Debug)]
pub struct Piece {
    /// What it holds.
    pub kind: Kind,
    /// Its square's column.
    pub x: i32,
    /// Its square's row.
    pub z: i32,
    /// Floats, counts and packed bytes, laid out by kind.
    pub words: Vec<u32>,
}

/// The pieces that wait to be made.
#[derive(Default)]
pub(super) struct Pieces {
    // Where the saved camera looks (x, y, z), its turn and tilt, and how far away it is.
    home: [f32; 6],
    due: BTreeSet<Key>,
    nearest: Vec<Key>,
    eye: [f64; 2],
    sites: Option<HashMap<TileKey, Vec<usize>>>,
    // The graded squares that were made, so that a whole reset takes away those it ends.
    graded: BTreeSet<TileKey>,
    buildings: Option<(u64, u64, u64)>,
    models: HashMap<String, u32>,
    yards: [BTreeMap<(i32, i32), u64>; 3],
    // The game's numbers of its plants' patches, and the number of all of them.
    patches: (u64, HashMap<i64, u64>),
    parked: ParkedPublication,
    cars: BTreeMap<(i32, i32), ParkedUpdate>,
    // The numbers that change with the parcels, and those of each square that has any.
    zoned: [u64; 6],
    plots: BTreeMap<(i32, i32), u64>,
    // The numbers of the land's shape and of its types, whole and by terrain patch.
    land: [u64; 2],
    shapes: HashMap<(usize, usize), [u64; 2]>,
    roadside: BTreeMap<SurfaceChunkKey, Vec<u32>>,
    // The numbers of the fields, of the pits and of the bare compartments.
    worked: [u64; 3],
    chimneys: ChimneySmoke,
    smoke: BTreeMap<(i32, i32), Vec<u32>>,
    select: SelectScratch,
    patch: PatchTilesScratch,
}

impl Pieces {
    pub(super) fn new(home: [f32; 6]) -> Self {
        Self { home, ..Self::default() }
    }

    /// The next piece due, `None` when all are made.
    pub(super) fn next(&mut self, core: &mut SimCore, eye: Option<Vector3>) -> Option<Piece> {
        core.prepare_site_queries();
        self.mark(core);
        let eye = eye.map_or([0.0; 2], |eye| [f64::from(eye.x), f64::from(eye.z)]);
        let far = |&(kind, x, z): &Key| {
            let side = match kind {
                Kind::Roads | Kind::Roadside => f64::from(core.transit_network.roadbed.chunk_span_m()),
                Kind::Ground => TILE_M,
                Kind::Yards | Kind::Things | Kind::Parked | Kind::Plots | Kind::Smoke => YARD_M,
                Kind::Plants => GROVE_M,
                // Under the hand, so before everything but the land itself.
                Kind::Shape => return -2.5,
                Kind::Worked | Kind::Felled | Kind::Deposits => return 0.0,
                // The land, the names and the buildings come first, in this order.
                _ => return kind as u32 as f64 - 3.0,
            };
            let origin = if matches!(kind, Kind::Roads | Kind::Roadside) {
                core.transit_network.roadbed.chunk_origin_m()
            } else {
                (0.0, 0.0)
            };
            let off = |k: i32, origin: f32, eye: f64| {
                (f64::from(origin) + (f64::from(k) + 0.5) * side - eye).abs() - side / 2.0
            };
            off(x, origin.0, eye[0]).max(off(z, origin.1, eye[1])).max(0.0)
        };
        // Until a change or a camera move the remaining order still holds.
        if self.nearest.len() != self.due.len() || eye != self.eye {
            self.eye = eye;
            self.nearest.clear();
            self.nearest.extend(self.due.iter().rev().copied());
            self.nearest.sort_by(|a, b| far(b).total_cmp(&far(a)));
        }
        let (kind, x, z) = loop {
            let key = self.nearest.pop()?;
            self.due.remove(&key);
            let (kind, x, z) = key;
            if kind != Kind::Roadside {
                break key;
            }
            let words = roadside(core, (x, z));
            if self.roadside.get(&(x, z)).map_or(&[][..], Vec::as_slice) == words {
                continue;
            }
            if words.is_empty() {
                self.roadside.remove(&(x, z));
            } else {
                self.roadside.insert((x, z), words.clone());
            }
            return Some(Piece { kind, x, z, words });
        };
        let words = match kind {
            Kind::Land => {
                self.shape(core, false);
                land(core, self.home)
            }
            Kind::Shape => shape(core, x as usize, z as usize),
            Kind::Names => self.names(core),
            Kind::Buildings => self.buildings(core),
            Kind::Roadside => unreachable!(),
            Kind::Roads => roads(core, (x, z)),
            Kind::Ground => {
                let tile = TileKey { x, z };
                let sites = self.sites.get_or_insert_with(|| sites_by_tile(&core.allocator));
                ground(core, tile, sites.get(&tile).map_or(&[], Vec::as_slice))
            }
            Kind::Yards => yards(core, (x, z)),
            Kind::Worked => industry::worked(core),
            Kind::Felled => industry::felled(core),
            Kind::Deposits => industry::deposits(core),
            Kind::Plants => plants(core, x, z),
            Kind::Things => things(core, (x, z)),
            Kind::Smoke => self.smoke.remove(&(x, z)).unwrap_or_default(),
            Kind::Parked => self.cars.get(&(x, z)).map_or_else(Vec::new, parked),
            Kind::Plots => {
                let mut parcels = ChunkParcels::default();
                parcels_in_chunk(&core.parcels, [x, z], &mut parcels);
                zoning::plots(&parcels)
            }
        };
        Some(Piece { kind, x, z, words })
    }

    // Finds what changed since the last call. O(1) when nothing did.
    fn mark(&mut self, core: &mut SimCore) {
        if core.network_dirty {
            core.precompute_road_mesh_data();
            let chunks = std::mem::take(&mut core.pending_road_mesh_chunks);
            self.due.extend(chunks.iter().flat_map(|&(x, z)| [(Kind::Roads, x, z), (Kind::Roadside, x, z)]));
            core.acknowledge_network_render_generation(core.road_tool_surface_generation);
        }
        // A loaded city's garden things wait for this.
        crate::nodes::simulation_node::vegetation_api::publish_yards(core);
        for edit in core.take_graded_edits() {
            self.sites = None;
            self.edit(core, &edit);
        }
        if self.buildings.is_none() {
            self.whole(core);
        }
        if core.vegetation_edits.epoch() != self.patches.0 {
            self.patches.0 = core.vegetation_edits.epoch();
            for (key, number) in core.vegetation_edits.patch_generations() {
                if self.patches.1.insert(key, number) != Some(number) {
                    self.due.extend(groves_of(core, key));
                }
            }
        }
        core.show_changed_yards();
        core.build_lot_paint();
        core.build_lot_edges();
        core.build_lot_fences();
        core.publish_parked_chunks(&mut self.parked);
        for update in self.parked.unseen() {
            self.due.insert((Kind::Parked, update.key.0, update.key.1));
            self.cars.insert(update.key, update.clone());
        }
        self.parked.acknowledge(self.parked.serial);
        self.zone(core);
        if self.chimneys.update(&core.allocator, core.world_epoch, core.time.day_index) {
            for (key, chunk) in self.chimneys.changed() {
                let rows = chunk.map_or(&[][..], |chunk| &chunk.rows);
                self.smoke.insert(key, rows.iter().map(|row| row.to_bits()).collect());
                self.due.insert((Kind::Smoke, key.0, key.1));
            }
            self.chimneys.acknowledge();
        }
        self.shape(core, true);
        let now = [
            core.agriculture.visual_revision(),
            core.resource_extraction.visual_revision(),
            core.felled_ground.revision(),
        ];
        let was = std::mem::replace(&mut self.worked, now);
        if now[..2] != was[..2] {
            self.due.insert((Kind::Worked, 0, 0));
        }
        if now[2] != was[2] {
            self.due.insert((Kind::Felled, 0, 0));
        }
        let allocator = &core.allocator;
        let now = (core.world_epoch, allocator.building_ref_revision, allocator.building_visual_revision);
        if self.buildings.replace(now) != Some(now) {
            self.sites = None;
            self.due.insert((Kind::Buildings, 0, 0));
        }
        let rows = [
            (Kind::Yards, core.lot_edges.publication()),
            (Kind::Yards, core.parking.paint_publication()),
            (Kind::Things, core.lot_fences.publication()),
        ];
        for (seen, (kind, rows)) in self.yards.iter_mut().zip(rows) {
            let gone: Vec<_> = seen.keys().filter(|key| !rows.chunks.contains_key(key)).copied().collect();
            for key in gone {
                seen.remove(&key);
                self.due.insert((kind, key.0, key.1));
            }
            for (&key, chunk) in rows.chunks.iter() {
                if seen.insert(key, chunk.version) != Some(chunk.version) {
                    self.due.insert((kind, key.0, key.1));
                }
            }
        }
    }

    // The squares whose parcels changed. O(1) when none did.
    fn zone(&mut self, core: &SimCore) {
        if core.parcels.in_job() {
            return;
        }
        let now = draw_epochs(&core.parcels, core.world_epoch);
        if std::mem::replace(&mut self.zoned, now) == now {
            return;
        }
        let (width, depth) = core.heightmap.world_size();
        let [i, j] = [width, depth].map(|size| (f64::from(size) / 2.0 / YARD_M).ceil() as i32);
        let mut scratch = ChunkParcels::default();
        for key in (-j..j).flat_map(|z| (-i..i).map(move |x| (x, z))) {
            let revision = parcels_revision(&core.parcels, [key.0, key.1], &mut scratch);
            if self.plots.insert(key, revision).unwrap_or(0) != revision {
                self.due.insert((Kind::Plots, key.0, key.1));
            }
        }
    }

    /// A terrain patch whose land a brush has changed.
    pub(super) fn shaped(&mut self, x: usize, z: usize) {
        self.due.insert((Kind::Shape, x as i32, z as i32));
    }

    /// The graded squares under a brush at work, which has not yet told the city of its changes.
    pub(super) fn under(&mut self, x: f32, z: f32, radius: f32) {
        let tile = |m: f32| (f64::from(m) / TILE_M).floor() as i32;
        for j in tile(z - radius)..=tile(z + radius) {
            for i in tile(x - radius)..=tile(x + radius) {
                if self.graded.contains(&TileKey { x: i, z: j }) {
                    self.due.insert((Kind::Ground, i, j));
                }
            }
        }
    }

    // The terrain patches whose land was shaped or painted; `tell` is off where the page gets all
    // of the land anyway. O(1) when none was.
    fn shape(&mut self, core: &SimCore, tell: bool) {
        let now = [core.heightmap.source_generation(), core.biome_map.edit_generation()];
        let before = std::mem::replace(&mut self.land, now);
        // The land is due already when nothing was read before.
        if tell && (before == now || before == [0; 2]) {
            return;
        }
        for z in 0..core.heightmap.render_patch_rows() {
            for x in 0..core.heightmap.render_patch_cols() {
                let Some((x0, z0, x1, z1)) = core.heightmap.render_patch_world_bounds(x, z) else {
                    continue;
                };
                let now = [
                    core.terrain_payload_patch_generations.get(&(x, z)).copied().unwrap_or(0),
                    core.biome_map.class_generation_over((x0, z0), (x1, z1)),
                ];
                if self.shapes.insert((x, z), now).unwrap_or_default() != now && tell {
                    self.shaped(x, z);
                }
            }
        }
    }

    fn edit(&mut self, core: &SimCore, edit: &GradedEdit) {
        let selection = edit.select(&mut self.select);
        if !selection.all {
            for (_, tiles) in selection.levels.iter().filter(|(level, _)| *level == Level::Gl0) {
                for &tile in tiles {
                    self.square(tile);
                    if self.roadside.is_empty() {
                        continue;
                    }
                    // A sign can slide 30 m and look another six behind the kerb.
                    let [x, z] = tile.origin();
                    let bed = &core.transit_network.roadbed;
                    let a = bed.chunk_key_at(x - 36.0, z - 36.0);
                    let b = bed.chunk_key_at(x + TILE_M + 36.0, z + TILE_M + 36.0);
                    for i in a.0..=b.0 {
                        for j in a.1..=b.1 {
                            if self.roadside.contains_key(&(i, j)) {
                                self.due.insert((Kind::Roadside, i, j));
                            }
                        }
                    }
                }
            }
        } else {
            self.whole(core);
        }
    }

    fn whole(&mut self, core: &SimCore) {
        let side = |size: f32| (f64::from(size) / 2.0 / TILE_M).ceil() * TILE_M;
        let (width, depth) = core.heightmap.world_size();
        let (x, z) = (side(width), side(depth));
        let (mut tiles, mut listed) = (Vec::new(), Vec::new());
        // In the game's own patches: the listing takes tiles times edges.
        let from = |half: f64| (0..(2.0 * half / YARD_M).ceil() as i32).map(move |i| f64::from(i) * YARD_M - half);
        for z0 in from(z) {
            for x0 in from(x) {
                let found = graded_tiles_in_rect(
                    &core.heightmap,
                    &core.transit_network.roadbed,
                    &core.allocator,
                    [x0, z0, (x0 + YARD_M).min(x), (z0 + YARD_M).min(z)],
                    &mut self.patch,
                    &mut listed,
                );
                debug_assert!(found.is_ok(), "the sites were made ready");
                tiles.append(&mut listed);
            }
        }
        self.due.extend(self.roadside.keys().map(|&(x, z)| (Kind::Roadside, x, z)));
        tiles.extend(&self.graded);
        tiles.into_iter().for_each(|tile| self.square(tile));
        self.due.extend([(Kind::Land, 0, 0), (Kind::Names, 0, 0), (Kind::Deposits, 0, 0)]);
        let groves = |half: f64| -((half / GROVE_M).ceil() as i32)..(half / GROVE_M).ceil() as i32;
        for j in groves(z) {
            self.due.extend(groves(x).map(|i| (Kind::Plants, i, j)));
        }
    }

    // A changed square of ground, and the plants on it.
    fn square(&mut self, tile: TileKey) {
        self.graded.insert(tile);
        let grove = |k: i32| k.div_euclid((GROVE_M / TILE_M) as i32);
        self.due.extend([(Kind::Ground, tile.x, tile.z), (Kind::Plants, grove(tile.x), grove(tile.z))]);
    }

    fn model(&mut self, asset: &str) -> u32 {
        if let Some(&number) = self.models.get(asset) {
            return number;
        }
        let number = self.models.len() as u32;
        self.models.insert(asset.to_owned(), number);
        self.due.insert((Kind::Names, 0, 0));
        number
    }

    // The models' names in the order of their numbers, the cars' by look, and each number of a
    // thing with its name; an empty line between them.
    fn names(&self, core: &SimCore) -> Vec<u32> {
        let mut names: Vec<_> = self.models.iter().collect();
        names.sort_unstable_by_key(|(_, number)| **number);
        let models = names.into_iter().map(|(name, _)| name.as_str());
        let cars = core.vehicle_catalogue.looks.iter()
            .map(|look| core.vehicle_catalogue.models[usize::from(look.model)].id.as_str());
        let catalogue = fence_catalogue(&core.allocator.registry);
        let things: Vec<_> = catalogue.iter()
            .filter(|piece| !piece.asset.is_empty())
            .map(|piece| format!("{} {}", piece.code, piece.asset))
            .collect();
        let things = things.iter().map(String::as_str);
        // One line per head. Negative codes are street models, the rest are lot row codes,
        // including lamps already modelled as part of a building.
        let head = |code: i64, [x, y, z]: [f32; 3]| {
            let [range, mean] = lamp_profile(y);
            format!("{code} {x} {y} {z} {range} {mean}")
        };
        let mut lamps = Vec::new();
        for (kind, points) in LIGHT_POINTS.iter().enumerate() {
            lamps.extend(points.iter().map(|&p| head(-1 - kind as i64, p)));
        }
        for piece in &catalogue {
            if let Some(lamp) = piece.lamp {
                lamps.extend(lamp.heads().map(|p| head(i64::from(piece.code), p)));
            }
        }
        let all: Vec<_> = models.chain([""]).chain(cars).chain([""]).chain(things)
            .chain([""]).chain(lamps.iter().map(String::as_str)).collect();
        let mut text = all.join("\n").into_bytes();
        text.resize(text.len().next_multiple_of(4), b' ');
        text.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word)).collect()
    }

    // Eleven words each: the handle's two, model, x, y, z, turn, look, hours built, hours that takes, then
    // whether it is deserted in the lowest bit and over it the form of its plot (`site_plans`).
    fn buildings(&mut self, core: &SimCore) -> Vec<u32> {
        let allocator = &core.allocator;
        let clock = core.construction_clock_slots();
        let mut words = Vec::with_capacity(allocator.buildings.len() * 11);
        for (index, building) in allocator.buildings.iter().enumerate() {
            let manifest = allocator.registry.get(&building.asset_id).map(|entry| &entry.manifest);
            let front = manifest.map_or([0.0, 0.0, 1.0], |manifest| manifest.building_frontage_forward());
            let (_, basis_z) = building_local_xz_basis(building.facing_dir, front);
            let look = manifest
                .and_then(|manifest| manifest.building.as_ref()?.appearance.as_ref())
                .map_or(0, |appearance| appearance.scheme_for(building.appearance_key()));
            // The page counts on by itself between two of these: hours since it began, hours it takes.
            let takes = if building.is_under_construction() { f32::from(building.construction_total_hours) } else { 0.0 };
            let worked = building.construction_progress(clock) * takes;
            let form = building.plot_choice.map_or(0, |choice| 1 + u32::from(choice.byte()));
            let handle = allocator.building_handles.handle(index).to_bits();
            words.extend([handle as u32, (handle >> 32) as u32]);
            words.push(self.model(&building.asset_id));
            words.extend([
                building.center_x,
                building.support_height_m,
                building.center_y,
                basis_z.x.atan2(basis_z.y),
            ].map(f32::to_bits));
            words.extend([look as u32, worked.to_bits(), takes.to_bits(), u32::from(building.is_deserted) | form << 1]);
        }
        words
    }
}

// The squares of plants over the game's patch `key`.
fn groves_of(core: &SimCore, key: i64) -> impl Iterator<Item = Key> + use<> {
    let bounds = core
        .heightmap
        .render_patch_world_bounds((key >> 32) as i32 as usize, key as i32 as usize);
    let over = |min: f32, max: f32| {
        (f64::from(min) / GROVE_M).floor() as i32..(f64::from(max) / GROVE_M).ceil() as i32
    };
    bounds.into_iter().flat_map(move |(min_x, min_z, max_x, max_z)| {
        let x = over(min_x, max_x);
        over(min_z, max_z).flat_map(move |z| x.clone().map(move |x| (Kind::Plants, x, z)))
    })
}

// The saved view, samples a side, their spacing, then the heights, the water's depth and the kind of ground.
fn land(core: &SimCore, home: [f32; 6]) -> Vec<u32> {
    let heights = core.heightmap.clone_source_dense();
    let side = heights.len().isqrt();
    let cell = core.heightmap.cell_size_m();
    let mut words = home.map(f32::to_bits).to_vec();
    words.extend([side as u32, cell.to_bits()]);
    words.extend(heights.iter().map(|h| h.to_bits()));
    words.extend(core.watermap.clone_baseline_depth_dense().iter().map(|d| d.to_bits()));
    // One a height, as the save keeps them.
    words.extend(core.biome_map.packed_dense().into_iter().map(u32::from));
    words
}

// A terrain patch: its first sample's column and row, its samples across and down, their heights,
// and their land types a word each. O(samples).
fn shape(core: &SimCore, x: usize, z: usize) -> Vec<u32> {
    let terrain = &core.heightmap;
    let Some((x0, z0, x1, z1)) = terrain.render_patch_world_bounds(x, z) else {
        return Vec::new();
    };
    let sample = |x: f32, z: f32| {
        let (i, j) = terrain.world_to_grid_coords(x, z);
        (i.round() as usize, j.round() as usize)
    };
    let ((i0, j0), (i1, j1)) = (sample(x0, z0), sample(x1, z1));
    let mut words = vec![i0 as u32, j0 as u32, (i1 - i0 + 1) as u32, (j1 - j0 + 1) as u32];
    let all = || (j0..=j1).flat_map(|j| (i0..=i1).map(move |i| (i, j)));
    words.extend(all().map(|(i, j)| terrain.get_height(i, j).to_bits()));
    words.extend(all().map(|(i, j)| u32::from(core.biome_map.packed_at(i, j))));
    words
}

/// A mesh in the page's own terms: [`FLOATS`](Self::FLOATS) a corner, each corner once.
#[derive(Default)]
struct Mesh {
    corners: Vec<[u32; Self::FLOATS]>,
    index: Vec<u32>,
    seen: HashMap<[u32; Self::FLOATS], u32>,
}

/// What a surface is; the numbers are the page's (`ZONE` in `src/roads/layout.ts` there).
#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
enum Zone {
    Asphalt,
    Kerb,
    Walk,
    Gravel,
    Concrete = 5,
    Paint,
    Lawn,
}

impl Mesh {
    // Place, normal, then across, along, the way left and half the width, then the zone, the
    // line's pattern and how far from the start and the end the paint is open.
    const FLOATS: usize = 14;

    fn corner(&mut self, place: [f32; 3], normal: [f32; 3], lie: [f32; 4], make: [f32; 4]) -> u32 {
        let mut corner = [0; Self::FLOATS];
        let floats = place.into_iter().chain(normal).chain(lie).chain(make);
        corner.iter_mut().zip(floats).for_each(|(word, float)| *word = (float + 0.0).to_bits());
        *self.seen.entry(corner).or_insert_with(|| {
            self.corners.push(corner);
            self.corners.len() as u32 - 1
        })
    }

    /// How many corners, how many indices, the corners and the indices.
    fn write(&self, words: &mut Vec<u32>) {
        words.extend([self.corners.len() as u32, self.index.len() as u32]);
        words.extend(self.corners.as_flattened());
        words.extend(&self.index);
    }

    // Triangles as the game's road layers hold them, facing the other way round than the page's.
    // `dress` gives a corner's `lie` and `make` by its number, UV and colour.
    fn layer(
        &mut self,
        centre: [f32; 2],
        (vertices, normals, uvs, colors): (&[Vector3], &[Vector3], &[Vector2], &[Color]),
        dress: impl Fn(usize, Vector2, Color) -> ([f32; 4], [f32; 4]),
    ) {
        for first in (0..vertices.len()).step_by(3) {
            for k in [0, 2, 1].map(|k| first + k) {
                let [p, n] = [vertices[k], normals[k]];
                let (lie, make) = dress(k, uvs[k], colors[k]);
                let corner = self.corner([p.x + centre[0], p.y, p.z + centre[1]], [n.x, n.y, n.z], lie, make);
                self.index.push(corner);
            }
        }
    }
}

// Concrete that no sun reaches: the walls and the ceiling of a tunnel (`LINED` in the page).
const LINED: f32 = Zone::Concrete as u8 as f32 + 0.25;

const fn zone(zone: Zone) -> [f32; 4] {
    [zone as u8 as f32, 0.0, 0.0, 0.0]
}

// The carriageway's half width from a road corner's colour (`road_asphalt.gdshader`), 0 where
// the road has no lanes, and whether it is gravel.
fn carriageway(color: Color) -> (f32, bool) {
    let [r, g, b, a] = [color.r, color.g, color.b, color.a].map(|c| (c * 255.0).round() as u32);
    let lanes = (r & 7) + (g & 7);
    let parked = (r >> 3 & 1) + (r >> 4 & 1);
    let half = lanes as f32 * crate::config::LANE_WIDTH / 2.0
        + (g >> 3) as f32 / 4.0
        + parked as f32 * PARKING_LANE_WIDTH_M / 2.0;
    (if a > 127 && lanes > 0 { half } else { 0.0 }, b > 127)
}

fn roads(core: &SimCore, key: SurfaceChunkKey) -> Vec<u32> {
    let Some(chunk) = core.cached_road_mesh_chunks.get(&key) else {
        return Vec::new();
    };
    let centre = road_centre(core, key);
    let mut mesh = Mesh::default();
    let plain = |of: Zone| move |_: usize, _: Vector2, _: Color| ([0.0; 4], zone(of));
    let c: &NetworkMeshData = chunk;
    mesh.layer(centre, (&c.skirt_vertices, &c.skirt_normals, &c.skirt_uvs, &c.skirt_colors), plain(Zone::Kerb));
    // The kerb's colour says gravel where a shoulder takes its place.
    let kerb = |_: usize, _: Vector2, color: Color| {
        ([0.0; 4], zone(if color.a < 0.5 { Zone::Gravel } else { Zone::Kerb }))
    };
    mesh.layer(centre, (&c.curb_vertices, &c.curb_normals, &c.curb_uvs, &c.curb_colors), kerb);
    mesh.layer(
        centre,
        (&c.raised_step_vertices, &c.raised_step_normals, &c.raised_step_uvs, &c.raised_step_colors),
        kerb,
    );
    // Split between walking and cycling: metres from the line between the halves, metres along, and
    // the width of the cycling half.
    let walk = |_: usize, uv: Vector2, color: Color| match (color.b * 255.0).round() {
        split if split > 127.5 => ([uv.y, uv.x, 0.0, 0.0], [Zone::Walk as u8 as f32, (split - 128.0) * 0.1, 0.0, 0.0]),
        _ => ([0.0; 4], zone(Zone::Walk)),
    };
    mesh.layer(centre, (&c.sidewalk_vertices, &c.sidewalk_normals, &c.sidewalk_uvs, &c.sidewalk_colors), walk);
    mesh.layer(
        centre,
        (&c.road_vertices, &c.road_normals, &c.road_uvs, &c.road_colors),
        |k, uv, color| {
            // A crossing's bars are half a metre wide each metre and 2.5 m long; the page's
            // are measured from the middle of one and lie 0.9 to 3.9 m along.
            let first = k - k % 3;
            if c.road_crossings[first..first + 3].iter().all(|crossing| crossing.z > 0.5) {
                let crossing = c.road_crossings[k];
                let lie = [crossing.x - 0.25, 2.4 + crossing.y * 1.2, 0.0, 1000.0];
                return (lie, [Zone::Asphalt as u8 as f32, 0.0, 1.0, 0.0]);
            }
            let (half, gravel) = carriageway(color);
            ([uv.y, uv.x, 0.0, half], zone(if gravel { Zone::Gravel } else { Zone::Asphalt }))
        },
    );
    mesh.layer(
        centre,
        (&c.marking_vertices, &c.marking_normals, &c.marking_uvs, &c.marking_colors),
        |_, uv, _| ([0.0, uv.x, 0.0, 0.0], [Zone::Paint as u8 as f32, uv.y, 0.0, 0.0]),
    );
    mesh.layer(
        centre,
        (&c.concrete_vertices, &c.concrete_normals, &c.concrete_uvs, &c.concrete_colors),
        plain(Zone::Concrete),
    );
    // Inside a tunnel: how far along it from its lamps, and how high.
    mesh.layer(
        centre,
        (&c.lining_vertices, &c.lining_normals, &c.lining_uvs, &c.lining_colors),
        |_, uv, color| {
            if color.a < 0.5 { ([uv.x, uv.y, 0.0, 0.0], [LINED, 0.0, 0.0, 0.0]) } else { ([0.0; 4], zone(Zone::Concrete)) }
        },
    );
    mesh.layer(
        centre,
        (&c.median_grass_vertices, &c.median_grass_normals, &c.median_grass_uvs, &c.median_grass_colors),
        plain(Zone::Lawn),
    );
    let mut words = Vec::new();
    mesh.write(&mut words);
    words
}

fn road_centre(core: &SimCore, key: SurfaceChunkKey) -> [f32; 2] {
    let bed = &core.transit_network.roadbed;
    let (span, origin) = (bed.chunk_span_m(), bed.chunk_origin_m());
    [(key.0, origin.0), (key.1, origin.1)]
        .map(|(k, origin)| render_frame_centre(origin + k as f32 * span, span))
}

// The same two passes as PoleClearer. A count of lights, then lights and signs, five floats each.
fn roadside(core: &SimCore, key: SurfaceChunkKey) -> Vec<u32> {
    let Some(c) = core.cached_road_mesh_chunks.get(&key) else {
        return Vec::new();
    };
    if c.street_lights.is_empty() && c.road_signs.is_empty() {
        return Vec::new();
    }
    let [x, z] = road_centre(core, key);
    let origin = Vector3::new(x, 0.0, z);
    let lights = c.street_lights.iter().map(|l| (l.position + origin, l.yaw, 12.0)).collect::<Vec<_>>();
    let signs = c.road_signs.iter().map(|s| (s.position + origin, s.yaw, sign_slide_m(s.kind as u8))).collect::<Vec<_>>();
    let mut words = Vec::with_capacity(1 + 5 * (lights.len() + signs.len()));
    words.push(lights.len() as u32);
    let mut push = |p: Vector3, yaw: f32, kind: u8| {
        words.extend([p.x, p.y, p.z, yaw, f32::from(kind)].map(f32::to_bits));
    };
    core.with_graded_surface(|surface, scratch| {
        let placed = SurfaceView::clear_on(surface, scratch, &lights, &[]);
        let poles = placed.iter().map(|p| Vector2::new(p.x, p.z)).collect::<Vec<_>>();
        for (p, l) in placed.into_iter().zip(&c.street_lights) {
            push(p, l.yaw, l.kind as u8);
        }
        let placed = SurfaceView::clear_on(surface, scratch, &signs, &poles);
        for (p, s) in placed.into_iter().zip(&c.road_signs) {
            push(p, s.yaw, s.kind as u8);
        }
    });
    words
}

// What takes a place of the ground first: a road leaves nothing of it.
const ROAD: u32 = u32::MAX;
// Cuts from here on are the tunnel mouths, in order.
const MOUTH: u32 = 1000;

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

// Marks in `taken`, a byte a square metre of the tile at `origin`, those a convex piece touches.
fn take(taken: &mut [u8], origin: [f64; 2], outline: &[[f64; 2]], what: u8) {
    const N: usize = TILE_M as usize;
    let at: Vec<_> = outline.iter().map(|p| [p[0] - origin[0], p[1] - origin[1]]).collect();
    let reach = |axis: usize| {
        let low = at.iter().fold(f64::MAX, |low, p| low.min(p[axis]));
        let high = at.iter().fold(f64::MIN, |high, p| high.max(p[axis]));
        (low.max(0.0) as usize).min(N)..(high.max(0.0).ceil() as usize).min(N)
    };
    let twice: f64 = (0..at.len()).map(|i| {
        let [a, b] = [at[i], at[(i + 1) % at.len()]];
        a[0] * b[1] - a[1] * b[0]
    }).sum();
    for j in reach(1) {
        for i in reach(0) {
            let middle = [i as f64 + 0.5, j as f64 + 0.5];
            let touched = (0..at.len()).all(|k| {
                let [a, b] = [at[k], at[(k + 1) % at.len()]];
                let normal = [(a[1] - b[1]) * twice.signum(), (b[0] - a[0]) * twice.signum()];
                let off = dot(normal, [middle[0] - a[0], middle[1] - a[1]]);
                off > -0.5 * (normal[0].abs() + normal[1].abs())
            });
            if touched && taken[j * N + i] != 1 {
                taken[j * N + i] = what;
            }
        }
    }
}

// Whether an outline's bounds meet the area `near`.
fn meets(outline: &[[f64; 2]], near: [f64; 4]) -> bool {
    [0, 1].into_iter().all(|k| outline.iter().any(|p| p[k] > near[k]) && outline.iter().any(|p| p[k] < near[k + 2]))
}

fn lawn(allocator: &BuildingAllocator, index: usize) -> Vec<[f64; 2]> {
    let Some(building) = allocator.buildings.get(index) else { return Vec::new() };
    if let LandKind::Built(id) = building.parcel_id.kind()
        && let Some(land) = allocator.parcel_lands.get(&id)
    {
        return land.iter().map(|p| p.map(|mm| mm as f64 / 1000.0)).collect();
    }
    allocator.building_sites[index].lot_footprint_world.iter().map(|p| [p.x, p.y].map(f64::from)).collect()
}

// Keep the allocator's order: the first cut wins. Walls and paving may overhang the lawn.
fn sites_by_tile(allocator: &BuildingAllocator) -> HashMap<TileKey, Vec<usize>> {
    let mut out = HashMap::new();
    for (index, site) in allocator.building_sites.iter().enumerate() {
        let paving = site.surfaces.iter().flat_map(|surface| &surface.vertices_world);
        let walls = site.walls.iter().flat_map(|walls| walls.boxes()).flatten();
        let mut low = [i32::MAX; 2];
        let mut high = [i32::MIN; 2];
        for point in lawn(allocator, index).into_iter().chain(paving.chain(walls).map(|p| [p.x, p.y].map(f64::from))) {
            for k in 0..2 {
                let at = (point[k] / TILE_M).floor() as i32;
                low[k] = low[k].min(at);
                high[k] = high[k].max(at);
            }
        }
        for z in low[1]..=high[1] {
            for x in low[0]..=high[0] {
                out.entry(TileKey { x, z }).or_insert_with(Vec::new).push(index);
            }
        }
    }
    out
}

// The square's graded ground, with the retaining walls where it stands higher than a road or a
// lot beside it.
fn bake(core: &SimCore, tile: TileKey) -> TilePayload {
    let mut baked = Vec::new();
    bake_tiles(&core.heightmap, &core.transit_network.roadbed, &core.allocator, &[tile], Level::Gl0, &mut baked)
        .expect("the building sites are ready");
    baked.pop().expect("one square in, one out")
}

// Takes the ground out of the tunnel mouths near `near`: it climbs from the road to the hill
// within a lattice step, right behind the mouth's frame. Gives the height each opens up to.
fn mouths(bed: &RoadbedSystem, near: [f64; 4], cuts: &mut Vec<Cut>) -> Vec<f64> {
    const DEEP_M: f64 = 2.0 * STEP_M;
    let mut pieces = Vec::new();
    bed.grounded_pieces_in_bounds([near[0] - 2.0, near[1] - 2.0, near[2] + 2.0, near[3] + 2.0], &mut pieces);
    let mut roofs = Vec::new();
    bed.for_each_tunnel_mouth(&pieces, |positions, run| {
        let [Some(a), Some(b)] = [run.first(), run.last()].map(|k| k.map(|&k| positions[k as usize])) else {
            return;
        };
        // The tunnel is on the right.
        let [dx, dz] = [b.x - a.x, b.z - a.z].map(|d| d / (b.x - a.x).hypot(b.z - a.z).max(0.01) * DEEP_M);
        let outline = [[a.x, a.z], [b.x, b.z], [b.x + dz, b.z - dx], [a.x + dz, a.z - dx]];
        Cut::of(MOUTH + roofs.len() as u32, &outline, cuts);
        roofs.push(a.y.min(b.y) + COLLAR_HEIGHT_M);
    });
    roofs
}

/// The square's lowest point and step, its heights as steps in halves of a word, a byte a square
/// metre (0 wild, 1 taken, 2 lawn), the bare ground (six floats a corner) and the rest as a mesh.
fn ground(core: &SimCore, tile: TileKey, nearby: &[usize]) -> Vec<u32> {
    let origin = tile.origin();
    // A row more on each side, for the slopes at the square's edge.
    const WIDE: usize = SIDE + 2;
    let baked = bake(core, tile);
    let heights = baked.heights(&core.heightmap);
    debug_assert_eq!(baked.samples, [WIDE; 2]);
    let h: Vec<f32> =
        (0..SIDE * SIDE).map(|k| heights[(k / SIDE + 1) * WIDE + k % SIDE + 1] as f32).collect();
    let near = [origin[0], origin[1], origin[0] + TILE_M, origin[1] + TILE_M];
    let mut cuts = Vec::new();
    let mut pieces: Vec<PieceId> = Vec::new();
    core.transit_network.roadbed.for_each_grounded_top_triangle_in_bounds(near, &mut pieces, |t| {
        Cut::of(ROAD, &t.map(|p| [p.x, p.z]), &mut cuts);
    });
    let roofs = mouths(&core.transit_network.roadbed, near, &mut cuts);
    let sites = nearby.iter().map(|&i| &core.allocator.building_sites[i]);
    for surface in sites.clone().flat_map(|site| &site.surfaces) {
        let outline: Vec<_> = surface.vertices_world.iter().map(|p| [p.x, p.y].map(f64::from)).collect();
        if !meets(&outline, near) {
            continue;
        }
        let zone = match surface.material {
            SiteSurfaceMaterial::Asphalt | SiteSurfaceMaterial::LotAsphalt => Zone::Asphalt,
            SiteSurfaceMaterial::Concrete => Zone::Concrete,
            SiteSurfaceMaterial::Gravel => Zone::Gravel,
        };
        Cut::of(zone as u32, &outline, &mut cuts);
    }
    for &index in nearby {
        let outline = lawn(&core.allocator, index);
        if meets(&outline, near) {
            Cut::of(Zone::Lawn as u32, &outline, &mut cuts);
        }
    }
    cuts.retain(|cut| meets(&cut.outline, near));
    let cuts = Cut::join(cuts);

    let mut taken = vec![0u8; (TILE_M * TILE_M) as usize];
    for cut in &cuts {
        take(&mut taken, origin, &cut.outline, if cut.what == Zone::Lawn as u32 { 2 } else { 1 });
    }
    for walls in sites.filter_map(|site| site.walls.as_ref()) {
        for outline in walls.boxes() {
            let outline: Vec<_> = outline.iter().map(|p| [p.x, p.y].map(f64::from)).collect();
            if meets(&outline, near) {
                take(&mut taken, origin, &outline, 1);
            }
        }
    }

    // The slope at a lattice point, and between them.
    let slope = |x: f64, z: f64| {
        let [u, v] = [(x - origin[0]) / STEP_M, (z - origin[1]) / STEP_M].map(|k| k.clamp(0.0, CELLS as f64));
        let [i, j] = [u, v].map(|k| (k as usize).min(CELLS - 1));
        let [s, t] = [u - i as f64, v - j as f64];
        let mut sum = [0.0; 2];
        for (a, b, share) in [(0, 0, (1.0 - s) * (1.0 - t)), (1, 0, s * (1.0 - t)), (0, 1, (1.0 - s) * t), (1, 1, s * t)] {
            let k = (j + b + 1) * WIDE + i + a + 1;
            sum[0] += share * (heights[k - 1] - heights[k + 1]);
            sum[1] += share * (heights[k - WIDE] - heights[k + WIDE]);
        }
        let long = (sum[0] * sum[0] + sum[1] * sum[1] + 4.0 * STEP_M * STEP_M).sqrt();
        [sum[0] / long, 2.0 * STEP_M / long, sum[1] / long].map(|k| k as f32)
    };
    let mut bare = Mesh::default();
    let mut dressed = Mesh::default();
    for t in triangles(&h) {
        let t = t.map(|k| {
            [origin[0] + (k % SIDE) as f64 * STEP_M, f64::from(h[k]), origin[1] + (k / SIDE) as f64 * STEP_M]
        });
        carve(t, &cuts, |what, piece: &[P]| {
            let over;
            let (mesh, make, piece) = match what {
                Some(ROAD) => return,
                Some(mouth) if mouth >= MOUTH => {
                    over = above(piece, roofs[(mouth - MOUTH) as usize]);
                    if over.len() < 3 {
                        return;
                    }
                    (&mut bare, [0.0; 4], over.as_slice())
                }
                None => (&mut bare, [0.0; 4], piece),
                Some(zone) => (&mut dressed, [zone as f32, 0.0, 0.0, 0.0], piece),
            };
            let corners: Vec<u32> = (piece.iter())
                .map(|p| mesh.corner(p.map(|m| m as f32), slope(p[0], p[2]), [0.0; 4], make))
                .collect();
            // The page's triangles go round with the ground on their right.
            let up = {
                let [a, b, c] = [piece[0], piece[1], piece[2]];
                (b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2]) > 0.0
            };
            for k in 2..corners.len() {
                let [a, b, c] = [corners[0], corners[k - 1], corners[k]];
                mesh.index.extend(if up { [a, b, c] } else { [a, c, b] });
            }
        });
    }

    for wall in baked.walls.iter().chain(&baked.pad_walls) {
        let [a, b] = [wall.a, wall.b].map(|p| [p[0] + origin[0] as f32, p[1] + origin[1] as f32]);
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let long = dx.hypot(dz);
        if long < 1e-4 {
            continue;
        }
        // It faces the lower side, on the left.
        let normal = [-dz / long, 0.0, dx / long];
        let corners = [(a, wall.bottom[0]), (b, wall.bottom[1]), (b, wall.top[1]), (a, wall.top[0])]
            .map(|(p, y)| dressed.corner([p[0], y, p[1]], normal, [0.0; 4], zone(Zone::Concrete)));
        dressed.index.extend([0, 1, 2, 0, 2, 3].map(|k| corners[k]));
    }

    let (low, high) = h.iter().fold((f32::MAX, f32::MIN), |(low, high), &h| (low.min(h), high.max(h)));
    let step = ((high - low) / 65535.0).max(1e-4);
    let mut steps: Vec<u16> = h.iter().map(|h| ((h - low) / step).round() as u16).collect();
    steps.push(0);
    let mut words = vec![low.to_bits(), step.to_bits()];
    words.extend(steps.as_chunks::<2>().0.iter().map(|[a, b]| u32::from(*a) | u32::from(*b) << 16));
    words.extend(taken.as_chunks::<4>().0.iter().map(|bytes| u32::from_le_bytes(*bytes)));
    words.extend([bare.corners.len() as u32, bare.index.len() as u32]);
    words.extend(bare.corners.iter().flat_map(|corner| &corner[..6]));
    words.extend(&bare.index);
    dressed.write(&mut words);
    words
}

fn rows(chunk: &RowsChunk) -> Vec<f32> {
    let mut rows = vec![0.0; chunk.len()];
    chunk.copy_rows(&mut rows);
    rows
}

// A yard square's kerbs, stone rows, gravel mouths and painted bays, as one mesh.
fn yards(core: &SimCore, key: (i32, i32)) -> Vec<u32> {
    let mut mesh = Mesh::default();
    if let Some(chunk) = core.lot_edges.publication().chunks.get(&key) {
        for row in rows(chunk).as_chunks::<16>().0 {
            edge(&mut mesh, row);
        }
    }
    if let Some(chunk) = core.parking.paint_publication().chunks.get(&key) {
        for row in rows(chunk).as_chunks::<12>().0 {
            let corners = [[-0.5, 0.0, -0.5], [0.5, 0.0, -0.5], [0.5, 0.0, 0.5], [-0.5, 0.0, 0.5]];
            face(&mut mesh, row, corners, Zone::Paint);
        }
    }
    let mut words = Vec::new();
    mesh.write(&mut words);
    if mesh.index.is_empty() { Vec::new() } else { words }
}

// The square's fences, garden props and graves as the game keeps them (`lot_fences.rs`): sixteen
// floats each, a row-major 3 x 4 transform, the number of the thing, its variant and two zeros.
fn things(core: &SimCore, key: (i32, i32)) -> Vec<u32> {
    let publication = core.lot_fences.publication();
    publication.chunks.get(&key).map_or_else(Vec::new, |chunk| rows(chunk).into_iter().map(f32::to_bits).collect())
}

// Seven words a parked car: x, y, z, turn, how far its nose is up, look and paint.
fn parked(update: &ParkedUpdate) -> Vec<u32> {
    let mut words = Vec::new();
    for (bucket, poses, custom, _) in update.chunk.rows() {
        for (t, custom) in poses.as_chunks::<12>().0.iter().zip(custom.as_chunks::<4>().0) {
            // The basis' z column points against the nose.
            let turn = (-t[2]).atan2(-t[10]);
            words.extend([t[3], t[7], t[11], turn, (-t[6]).clamp(-1.0, 1.0).asin()].map(f32::to_bits));
            words.extend([u32::from(bucket), custom[3] as u32 & 63]);
        }
    }
    words
}

// A flat face with four corners, laid by a row-major 3 x 4 transform, seen from its upper or outer
// side.
fn face(mesh: &mut Mesh, row: &[f32], corners: [[f32; 3]; 4], of: Zone) {
    let at = corners.map(|p| {
        let lay = |r: usize| row[r] * p[0] + row[r + 1] * p[1] + row[r + 2] * p[2] + row[r + 3];
        Vector3::new(lay(0), lay(4), lay(8))
    });
    let normal = (at[2] - at[0]).cross(at[1] - at[0]);
    if normal.length_squared() < 1e-12 {
        return;
    }
    let normal = normal.normalized();
    let normal = if normal.y < -0.5 { -normal } else { normal };
    let corners = at.map(|p| mesh.corner([p.x, p.y, p.z], [normal.x, normal.y, normal.z], [0.0; 4], zone(of)));
    let [a, b, c, d] = corners;
    mesh.index.extend([a, c, b, a, d, c]);
}

// One piece of a paving's edge (`lot_edge.gdshader`): a metre long before its transform, its
// outer side at z = 0, its ends mitred and, where they are free, down at the ground.
fn edge(mesh: &mut Mesh, row: &[f32; 16]) {
    let [mitre_a, mitre_b, flags, kind] = [row[12], row[13], row[14], row[15]];
    let flags = flags as u32;
    let (width, top, of) = if kind == KIND_KERB {
        (KERB_WIDTH_M, 0.12, Zone::Kerb)
    } else if kind == KIND_FLUSH {
        (FLUSH_WIDTH_M, 0.02, Zone::Kerb)
    } else {
        (0.13, 0.015, Zone::Gravel)
    };
    let long = row[0].hypot(row[8]).max(1e-4);
    let high = |low: u32| if flags & low == 0 { top } else { 0.0 };
    let (start, end) = (high(FLAG_START_LOW), high(FLAG_END_LOW));
    let (back_a, back_b) = (-0.5 - mitre_a / long, 0.5 + mitre_b / long);
    let foot = if of == Zone::Kerb { -0.05 } else { 0.0 };
    // Both ends down: the middle stands.
    let ridge = if start + end > 0.0 { [(-0.5, back_a, start), (0.5, back_b, end)].to_vec() } else {
        [(-0.5, back_a, 0.0), (0.0, (back_a + back_b) / 2.0, top), (0.5, back_b, 0.0)].to_vec()
    };
    for pair in ridge.windows(2) {
        let [(a, back_a, ya), (b, back_b, yb)] = [pair[0], pair[1]];
        face(mesh, row, [[a, ya, 0.0], [b, yb, 0.0], [back_b, yb, width], [back_a, ya, width]], of);
        if of == Zone::Kerb {
            face(mesh, row, [[a, foot, 0.0], [b, foot, 0.0], [b, yb, 0.0], [a, ya, 0.0]], of);
            face(mesh, row, [[back_a, ya, width], [back_b, yb, width], [back_b, foot, width], [back_a, foot, width]], of);
        }
    }
}

// How many plants, six floats each as the game packs them (x, y, z, turn, size, kind), then the
// hedges as x, z of their two ends.
fn plants(core: &SimCore, x: i32, z: i32) -> Vec<u32> {
    let origin = Vector2::new(x as f32, z as f32) * GROVE_M as f32;
    let plants = decorative_tree_patch(core, origin, GROVE_M as f32, true);
    let hedges = yard_hedges(core, origin, GROVE_M as f32);
    if plants.is_empty() && hedges.is_empty() {
        return Vec::new();
    }
    let ends = hedges.iter().flat_map(|(a, b)| [a.x, a.y, b.x, b.y]);
    let floats = plants.iter().copied().chain(ends).map(f32::to_bits);
    std::iter::once((plants.len() / 6) as u32).chain(floats).collect()
}
