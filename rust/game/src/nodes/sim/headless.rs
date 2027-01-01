// SPDX-License-Identifier: GPL-3.0-or-later

//! A saved city run without Godot, for the web version (`rust/web`) and its native twin: load,
//! step the frames the game's own thread steps, read who moves where, save.

mod answers;
mod bins;
mod ground;
mod happiness;
mod industry;
mod jobs;
mod land;
mod news;
mod orders;
mod pieces;
mod placing;
mod roads;
mod weather;
mod zoning;

pub use pieces::{Kind, Piece};
pub use weather::Weather;

use super::core::{FRAME_DT_S, SimCore};
use super::game_cli::pack_entries;
use super::render::building_sites::export;
use crate::assets::AssetManifest;
use crate::nodes::simulation_node::vegetation_api::{decorative_tree_patch, lay_starting_plants};
use crate::simulation::buildings::allocator::{LotRect, Site};
use crate::simulation::core::config::WorldConfig;
use crate::simulation::parcels::plot::PlotChoice;
use crate::simulation::save::check_save;
use crate::simulation::vegetation::VegetationConfig;
use crate::simulation::world_definition::check_world_definition;
use godot::builtin::{Vector2, Vector3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
use std::path::Path;

/// Frames in a second at 1x.
pub const FRAMES_PER_SECOND: u32 = 60;

/// The assets of a city's packs in the registry's order, as one text that needs no folders.
#[derive(Serialize, Deserialize)]
struct Packs(Vec<PackedAsset>);

#[derive(Serialize, Deserialize)]
struct PackedAsset {
    pack: String,
    // `asset.toml` as it is.
    manifest: String,
    // The bounds the game's import gives each part, where the pack has them.
    bounds: BTreeMap<String, [[f32; 3]; 2]>,
}

/// The packs named as `metrum-game --packs` names them (folders, `stock:REPO`), as the text
/// [`City::load`] reads, and warnings.
pub fn pack_assets(packs: &[String], base: &Path) -> Result<(String, Vec<String>), String> {
    let (entries, warnings) = pack_entries(packs, base)?;
    let mut assets = Vec::new();
    for (pack, manifest, dir) in entries {
        let path = Path::new(&dir).join("asset.toml");
        let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let bounds = (manifest.mesh_parts.iter())
            .filter_map(|part| Some((part.name.clone(), part.imported_bounds?)))
            .collect();
        assets.push(PackedAsset { pack, manifest: text, bounds });
    }
    let text = serde_json::to_string(&Packs(assets)).map_err(|e| e.to_string())?;
    Ok((text, warnings))
}

// Choices of a generated plot (`PlotChoice::from_byte`).
const PLOT_FORMS: u8 = 16;

/// The construction sites of the packs' buildings, by asset: a description in JSON and the boxes it
/// counts (`building_sites::export`). `forms` in it tells which of its plots a building stands on: first
/// the asset's own lot, then the one of each choice of a generated plot.
pub fn site_plans(packs: &[String], base: &Path) -> Result<Vec<(String, String, Vec<f32>)>, String> {
    let (entries, _) = pack_entries(packs, base)?;
    let ids: Vec<_> = entries.iter().map(|(pack, manifest, _)| manifest.qualified_id(pack)).collect();
    let mut core = SimCore::new(WorldConfig::default());
    core.replace_asset_registry(entries);
    let cell_m = core.config.zone_cell_m;
    Ok((ids.into_iter())
        .filter_map(|id| {
            let entry = core.allocator.registry.get(&id)?;
            let manifest = &entry.manifest;
            let building = manifest.building.as_ref()?;
            let cells = [building.lot_width_cells, building.lot_depth_cells];
            let mut lots: Vec<LotRect> = Vec::new();
            let forms: Vec<_> = (std::iter::once(None).chain((0..PLOT_FORMS).map(PlotChoice::from_byte)))
                .map(|choice| {
                    let lot = Site::of_placed(entry, choice, cells).lot(cell_m);
                    lots.iter().position(|&known| known == lot).unwrap_or_else(|| {
                        lots.push(lot);
                        lots.len() - 1
                    })
                })
                .collect();
            let front = manifest.building_frontage_forward();
            let (mut about, boxes) = export(entry.asset_dir.as_ref(), &manifest.mesh_parts, front, &lots);
            about["forms"] = forms.into();
            Some((id, about.to_string(), boxes))
        })
        .collect())
}

fn unpack(packs: &str) -> Result<Vec<(String, AssetManifest, String)>, String> {
    let Packs(assets) = serde_json::from_str(packs).map_err(|e| format!("packs: {e}"))?;
    (assets.into_iter())
        .map(|asset| {
            let mut manifest: AssetManifest = (asset.manifest.parse())
                .map_err(|e| format!("a manifest of {}: {e}", asset.pack))?;
            for part in &mut manifest.mesh_parts {
                part.imported_bounds = asset.bounds.get(&part.name).copied();
            }
            Ok((asset.pack, manifest, String::new()))
        })
        .collect()
}

// A new game on a world, as the game's own menu starts it (`start_new_game`).
fn start(core: &mut SimCore, world: &str) -> Result<(), String> {
    core.load_world_definition_internal(world, VegetationConfig::default())?;
    core.lay_starting_roads_internal();
    lay_starting_plants(core);
    core.finalize_network_render_products();
    Ok(())
}

/// A running city.
pub struct City {
    core: SimCore,
    // Of the cars and of the people.
    numbers: [Numbers; 2],
    eye: Option<Vector3>,
    pieces: pieces::Pieces,
    roads: roads::Roads,
    zoning: zoning::Zoning,
    areas: industry::Areas,
}

impl City {
    /// The city saved at `save`, or a new game on the world there, paused, with the assets of
    /// `packs` ([`pack_assets`]).
    pub fn load(save: &Path, packs: &str) -> Result<Self, String> {
        let path = save.to_str().ok_or("a save path must be UTF-8")?;
        let mut core = SimCore::new(WorldConfig::default());
        core.replace_asset_registry(unpack(packs)?);
        let view = if check_world_definition(save).is_ok() {
            start(&mut core, path)?;
            None
        } else {
            core.load_game_internal(path)?
        };
        let home = view.map_or([0.0, 0.0, 0.0, 0.0, -0.8, 400.0], |view| {
            let [x, y, z] = view.pivot;
            [x, y, z, view.yaw, view.pitch, view.distance]
        });
        Self::of(core, home)
    }

    /// Why the save at `save` would not load, by its first tables ([`check_save`]).
    pub fn check(save: &Path) -> Result<(), String> {
        check_save(save).map_err(|refused| refused.message)
    }

    /// The city of `core`, first seen from `home` ([`pieces::Pieces::new`]).
    pub(super) fn of(mut core: SimCore, home: [f32; 6]) -> Result<Self, String> {
        let mut roads = roads::Roads::default();
        roads.catch_up(&mut core)?;
        Ok(Self {
            core,
            numbers: Default::default(),
            eye: None,
            pieces: pieces::Pieces::new(home),
            roads,
            zoning: Default::default(),
            areas: Default::default(),
        })
    }

    /// The next piece of the city that is new or changed, the nearest to the camera first;
    /// `None` when there is none.
    pub fn piece(&mut self) -> Option<Piece> {
        self.pieces.next(&mut self.core, self.eye)
    }

    /// The answer to a question of the page's cards and economy window, both as JSON: the name of
    /// the game's own function and its arguments, `["get_building_info_at", x, z]`.
    pub fn ask(&mut self, question: &str) -> Result<String, String> {
        answers::answer(&mut self.core, &mut self.roads, &mut self.zoning, &mut self.pieces, &mut self.areas, question).map(|answer| answer.to_string())
    }

    /// Sets how many times faster than 1x the clock runs; 0 pauses.
    pub fn set_speed(&mut self, speed: f32) {
        self.core.time.speed_multiplier = speed;
    }

    /// Runs one frame, a [`FRAMES_PER_SECOND`]th of a second at the speed set.
    pub fn step(&mut self) {
        self.core.step_frame(FRAME_DT_S);
    }

    /// Sets where the camera is. Without it everyone is read, which in a big city costs as much
    /// as the simulation.
    pub fn look(&mut self, eye: [f32; 3]) {
        self.eye = Some(Vector3::from_array(eye));
    }

    /// Writes who is out now, within their draw distance of the camera, into `cars` and
    /// `people`. O(agents), and nothing is allocated.
    pub fn read_movers(&mut self, cars: &mut Movers, people: &mut Movers) {
        (cars.count, people.count) = (0, 0);
        let numbers = &mut self.numbers;
        self.core.each_mover(self.eye, |mover| {
            let list = usize::from(!mover.car);
            if let Some(id) = numbers[list].of(mover.id) {
                [&mut *cars, &mut *people][list].add(id, &mover);
            }
        });
        numbers.iter_mut().for_each(Numbers::end_reading);
    }

    /// The day and the minute of it, with its fraction.
    pub fn clock(&self) -> (u32, f64) {
        let time = &self.core.time;
        (time.day_index, f64::from(time.day_fraction()) * 1440.0)
    }

    /// What the sky, the wind and the rain are like.
    pub fn weather(&self) -> Weather {
        weather::now(&self.core.weather)
    }

    /// Residents, buildings, and the city's money.
    pub fn counts(&self) -> (usize, usize, f64) {
        let core = &self.core;
        (core.agents.len(), core.allocator.buildings.len(), core.treasury.balance)
    }

    /// Saves the city at `path`. The same city always gives the same save.
    pub fn save(&mut self, path: &Path) -> Result<(), String> {
        let path = path.to_str().ok_or("a save path must be UTF-8")?;
        self.core.save_game_settled_at(path, None, 0)
    }

    /// Every plant and rock of the map as the game deals them out, six numbers each
    /// (`get_decorative_tree_patch`), square by square from the north-west.
    pub fn plants(&mut self) -> Vec<f32> {
        const SQUARE_M: usize = 256;
        self.core.adopt_book_and_seal_take();
        self.core.prepare_site_queries();
        let (wide, deep) = self.core.heightmap.world_size();
        let squares = |side: f32| {
            let half = side as i32 / 2;
            (-half..half).step_by(SQUARE_M).map(|at| at as f32)
        };
        (squares(deep).flat_map(|z| squares(wide).map(move |x| Vector2::new(x, z))))
            .flat_map(|corner| decorative_tree_patch(&self.core, corner, SQUARE_M as f32, true))
            .collect()
    }
}

/// One car or person as it is drawn.
pub(crate) struct Mover {
    pub(crate) car: bool,
    pub(crate) id: i64,
    pub(crate) kind: u8,
    pub(crate) place: [f32; 3],
    /// 0 looks along +z and grows towards +x.
    pub(crate) heading: f32,
    pub(crate) speed: f32,
    pub(crate) steer: f32,
    /// 1 brakes, 2 signals left, 4 right, 8 has its beacon on. For people, the phase in 256ths.
    pub(crate) flags: u8,
    /// The number of a car's colour in its model's palette.
    pub(crate) paint: u8,
}

/// The most cars, and the most people, that are read at once. More than that go undrawn.
pub const MOST: usize = 4096;

/// Who is out, a list per property of which the first `count` entries count. The web version
/// hands it on as it lies in memory.
#[repr(C)]
pub struct Movers {
    /// How many are out.
    pub count: u32,
    /// x, y, z in metres, on the ground.
    pub places: [[f32; 3]; MOST],
    /// Radians, 0 along +z and growing towards +x.
    pub headings: [f32; MOST],
    /// Metres a second of the city.
    pub speeds: [f32; MOST],
    /// The front wheels' angle to the left, or a walker's look.
    pub steers: [f32; MOST],
    /// Below [`MOST`], one's own for as long as one is out, then free for another.
    pub ids: [u16; MOST],
    /// The car's look or the person's figure and ride bucket.
    pub kinds: [u8; MOST],
    /// 1 brakes, 2 signals left, 4 right, 8 has its beacon on. For people, the phase in 256ths.
    pub flags: [u8; MOST],
    /// The number of a car's colour in its model's palette, or the whole part of a walker’s phase.
    pub paints: [u8; MOST],
}

impl Default for Movers {
    fn default() -> Self {
        Self {
            count: 0,
            places: [[0.0; 3]; MOST],
            headings: [0.0; MOST],
            speeds: [0.0; MOST],
            steers: [0.0; MOST],
            ids: [0; MOST],
            kinds: [0; MOST],
            flags: [0; MOST],
            paints: [0; MOST],
        }
    }
}

impl Movers {
    fn add(&mut self, id: u16, mover: &Mover) {
        let at = self.count as usize;
        self.count += 1;
        self.places[at] = mover.place;
        self.headings[at] = mover.heading;
        self.speeds[at] = mover.speed;
        self.steers[at] = mover.steer;
        self.ids[at] = id;
        self.kinds[at] = mover.kind;
        self.flags[at] = mover.flags;
        self.paints[at] = mover.paint;
    }
}

// The number each one out has, by its lasting id, and whether it was out at the last reading.
struct Numbers {
    given: HashMap<i64, (u16, bool)>,
    free: Vec<u16>,
}

impl Default for Numbers {
    fn default() -> Self {
        Self { given: HashMap::with_capacity(MOST), free: (0..MOST as u16).rev().collect() }
    }
}

impl Numbers {
    fn of(&mut self, id: i64) -> Option<u16> {
        if let Some((number, out)) = self.given.get_mut(&id) {
            *out = true;
            return Some(*number);
        }
        let number = self.free.pop()?;
        self.given.insert(id, (number, true));
        Some(number)
    }

    // Frees the numbers of those gone since the last reading, for the next one.
    fn end_reading(&mut self) {
        let free = &mut self.free;
        self.given.retain(|_, (number, out)| {
            if !*out {
                free.push(*number);
            }
            std::mem::take(out)
        });
    }
}

/// [`City::ask`] of a test's city.
#[cfg(test)]
pub(super) fn ask(core: &mut SimCore, question: &str) -> Result<serde_json::Value, String> {
    answers::answer(core, &mut roads::Roads::default(), &mut zoning::Zoning::default(), &mut pieces::Pieces::default(), &mut industry::Areas::default(), question)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_number_stays_with_its_car_and_is_free_only_after_it_is_gone() {
        let mut numbers = Numbers::default();
        let mut out = |ids: &[i64]| -> Vec<u16> {
            let given = ids.iter().filter_map(|&id| numbers.of(id)).collect();
            numbers.end_reading();
            given
        };
        assert_eq!(out(&[1 << 40, 7, 9]), [0, 1, 2]);
        assert_eq!(out(&[9, 11, 1 << 40]), [2, 3, 0]);
        assert_eq!(out(&[12, 9]), [1, 2]);
        let crowd: Vec<i64> = (100..100 + MOST as i64 * 2).collect();
        assert_eq!(out(&crowd).len(), MOST - 2);
        assert_eq!(out(&crowd).len(), MOST);
    }
}
