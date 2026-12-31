// SPDX-License-Identifier: GPL-3.0-or-later

//! The land of farms, log landings, mines and peat works for the page: drawing its area after the
//! building is placed, the gravel roads a far forest needs, and changing it later. Every rule and
//! every word is the game's own; what the land then looks like comes as pieces.

use super::orders::outlines;
use super::roads::Roads;
use crate::nodes::sim::core::SimCore;
use crate::nodes::sim::core::ForestRoadOffer;
use crate::nodes::sim::editing::WorkAreaPreview;
use crate::nodes::sim::render::resources::peat_strip_row;
use crate::simulation::agriculture::{FIELD_POLYGON_LINK_DISTANCE_M, is_forest};
use crate::simulation::core::handles::Handle;
use crate::simulation::extraction::EXTRACTOR_POLYGON_LINK_DISTANCE_M;
use crate::simulation::resources::{DepositKind, RESOURCE_RICHNESS_MAX};
use crate::simulation::work_area::WorkAreaKind;
use godot::builtin::Vector2;
use serde_json::{Value, json};

/// The gravel roads the page was last shown with an area, which are built only as shown.
#[derive(Default)]
pub(super) struct Areas {
    offer: Option<ForestRoadOffer>,
}

fn flat(points: &[Vector2]) -> Vec<[f32; 2]> {
    points.iter().map(|p| [p.x, p.y]).collect()
}

fn polygon(value: Option<&Value>) -> Result<Vec<Vector2>, String> {
    let points = value.and_then(Value::as_array).ok_or("no corners")?;
    (points.iter())
        .map(|point| {
            let at = |k: usize| point.get(k).and_then(Value::as_f64).map(|m| m as f32);
            let point = Vector2::new(at(0).ok_or("no corner")?, at(1).ok_or("no corner")?);
            if point.is_finite() { Ok(point) } else { Err("no such place".to_owned()) }
        })
        .collect()
}

/// What a building that needs land of its own is told by: its handle and the lot its area starts
/// from. Nothing for any other building.
pub(super) fn pending(core: &SimCore, index: usize) -> Value {
    let building = &core.allocator.buildings[index];
    if !core.allocator.registry.is_industry_area_asset(&building.asset_id) {
        return Value::Null;
    }
    let lot = core.allocator.building_sites.get(index).map(|site| flat(&site.lot_footprint_world));
    json!({
        "id": core.allocator.building_handles.handle(index).to_bits(), "lot": lot,
        "reach": match core.work_area_kind(index) {
            WorkAreaKind::Extraction => EXTRACTOR_POLYGON_LINK_DISTANCE_M,
            _ => FIELD_POLYGON_LINK_DISTANCE_M,
        },
    })
}

impl Areas {
    /// Answers `question`, all about the building with the handle `id`: `["area_quote", id,
    /// corners, roads]` prices an area or says why it cannot be, with `roads` also those that would
    /// bring a forest within reach; `["area_build", id, corners, roads]` builds it, with `roads`
    /// those last shown too; `["area_change", id, corners before, corners]` moves one that stands;
    /// `["area_drop", id]` gives up a building that has none yet.
    pub(super) fn answer(&mut self, core: &mut SimCore, roads: &mut Roads, question: &[Value]) -> Result<Value, String> {
        let handle = question.get(1).and_then(Value::as_u64).ok_or("no building")?;
        let with_roads = question.get(3).and_then(Value::as_bool).unwrap_or(false);
        let gone = || json!({ "good": false, "why": "The building is gone" });
        let index = core.allocator.building_handles.resolve(Handle::from_bits(handle));
        let word = question[0].as_str().unwrap_or_default();
        if word == "area_drop" {
            self.offer = None;
            return Ok(json!(index.is_some_and(|index| core.cancel_pending_industry_building_internal(index))));
        }
        let corners = polygon(question.get(2))?;
        let Some(index) = index else {
            return Ok(gone());
        };
        match word {
            "area_quote" => {
                if with_roads {
                    self.offer = core.offer_forest_roads(index, &corners);
                    if let Some(offer) = &self.offer {
                        let mut said = quote(core, index, &offer.area, offer.area_cost, offer.utilities_per_day);
                        let lines: Vec<Vec<[f32; 2]>> = (offer.roads.iter())
                            .map(|road| road.points.iter().map(|p| [p.x, p.z]).collect())
                            .collect();
                        said["roads"] = json!({
                            "good": offer.can_build(), "say": offer.text(), "lines": lines,
                            "half": ForestRoadOffer::road_half_width_m(),
                        });
                        return Ok(said);
                    }
                }
                let preview = core.preview_work_area_internal(index, &corners).and_then(|area| {
                    let (cost, utilities) =
                        core.industry_area_quote_internal(index, area.area_m2, area.productive_m2)?;
                    Ok(quote(core, index, &area, cost, utilities))
                });
                Ok(preview.unwrap_or_else(|why| json!({ "good": false, "why": why })))
            }
            "area_build" => {
                let done = if with_roads {
                    let offer = self.offer.take().ok_or("no roads were offered")?;
                    core.commit_forest_area_with_roads(index, corners, &offer).map(|(_, publication)| {
                        roads.follow(publication);
                        roads.follow(core.finalize_network_render_products());
                    })
                } else if core.work_area_kind(index) == WorkAreaKind::Extraction {
                    core.commit_extractor_polygon_internal(index, corners).map(drop)
                } else {
                    core.commit_field_polygon_internal(index, corners).map(drop)
                };
                Ok(said(done))
            }
            "area_change" => {
                let building = &core.allocator.buildings[index];
                let centre = Vector2::new(building.center_x, building.center_y);
                let to = polygon(question.get(3))?;
                Ok(said(core.resize_field_polygon_internal(index, centre, &corners, to).map(drop)))
            }
            name => Err(format!("no such question: {name}")),
        }
    }
}

fn said(done: Result<(), String>) -> Value {
    json!({ "good": done.is_ok(), "why": done.err() })
}

fn quote(core: &SimCore, index: usize, area: &WorkAreaPreview, cost: f64, utilities: f32) -> Value {
    json!({
        "good": true, "area": area.area_m2, "price": cost, "utilities": utilities,
        "forest": core.forest_area_summary(index, area.area_m2, area.productive_m2),
        "takes": area.take.buildings.len(), "lots": outlines(core, &area.take.built),
    })
}

/// What a building's card says of its land, by the names of `get_building_info_at`.
pub(super) fn card(core: &SimCore, index: usize, set: &mut impl FnMut(&str, Value)) {
    let registry = &core.allocator.registry;
    let asset = &core.allocator.buildings[index].asset_id;
    if let Some(resource) = registry.extractor_resource(asset) {
        set("extractor_resource", json!(resource));
        let site = core.resource_extraction.site_for_building(index);
        set("extractor_has_site", json!(site.is_some()));
        if let Some(site) = site {
            set("extractor_area_m2", json!(site.area_m2));
            set("extractor_total_reserve_units", json!(site.total_reserve_units));
            set("extractor_available_reserve_units", json!(site.remaining_reserve_units()));
        }
    }
    if let Some(resource) = registry.field_resource(asset) {
        set("field_resource", json!(resource));
        let site = core.agriculture.site_for_building(index);
        set("field_has_site", json!(site.is_some()));
        if let Some(site) = site {
            set("building_id", json!(core.allocator.building_handles.handle(index).to_bits()));
            set("field_area_m2", json!(site.area_m2));
            set("field_polygon", json!(flat(&site.polygon_world)));
            if let Some(forest) = core.forest_area_summary(index, site.area_m2, site.productive_m2) {
                set("forest_summary", json!(forest));
                let tonnes = core.output_stock(index) / 1000.0;
                set("log_pile", json!(format!("{tonnes:.1} t")));
            }
        }
    }
}

/// The areas worked, a forest's aside: how many, then each one's kind (1 grain, 2 coal, 3 peat),
/// how many corners it has, the frame its strips lie in (`peat_strip_row`) and its corners.
pub(super) fn worked(core: &SimCore) -> Vec<u32> {
    let fields = (core.agriculture.sites().iter())
        .filter(|site| !is_forest(&site.resource_id))
        .map(|site| (1, &site.polygon_world));
    let pits = (core.resource_extraction.sites().iter())
        .map(|site| match DepositKind::from_resource_id(&site.resource_id) {
            Some(DepositKind::Peat) => (3, &site.polygon_world),
            _ => (2, &site.polygon_world),
        });
    let mut words = vec![0];
    for (kind, polygon) in fields.chain(pits) {
        words[0] += 1;
        words.extend([kind, polygon.len() as u32]);
        words.extend(peat_strip_row(polygon).map(f32::to_bits));
        words.extend(polygon.iter().flat_map(|p| [p.x.to_bits(), p.y.to_bits()]));
    }
    words
}

/// The compartments that stand bare (`FelledGround`): columns, rows, the low corner's x and z,
/// then two texels a word.
pub(super) fn felled(core: &SimCore) -> Vec<u32> {
    let ground = &core.felled_ground;
    if ground.bounds().is_none() {
        return Vec::new();
    }
    let ([columns, rows], bounds) = (ground.size(), ground.world_bounds());
    let mut words = vec![columns as u32, rows as u32, bounds.x.to_bits(), bounds.y.to_bits()];
    words.extend(ground.bytes().chunks(4).map(|four| {
        four.iter().rev().fold(0, |word, &byte| word << 8 | u32::from(byte))
    }));
    words
}

/// Where coal and peat lie: the first sample's column and row and how many across and down, then
/// a word each, coal's richness of 255 and peat's over it. Nothing on a map without either.
pub(super) fn deposits(core: &SimCore) -> Vec<u32> {
    let deposits = &core.resource_deposits;
    let kinds: Vec<_> = DepositKind::ALL.into_iter().filter(|&kind| deposits.has_deposits(kind)).collect();
    let (wide, deep) = deposits.grid_dimensions();
    let at = |x: usize, z: usize| {
        kinds.iter().fold(0, |word, &kind| {
            let share = f32::from(deposits.richness_at(kind, x, z)) / f32::from(RESOURCE_RICHNESS_MAX);
            word | ((share * 255.0).round() as u32) << (8 * kind as u32)
        })
    };
    let mut span: Option<[usize; 4]> = None;
    if !kinds.is_empty() {
        for (x, z) in (0..deep).flat_map(|z| (0..wide).map(move |x| (x, z))).filter(|&(x, z)| at(x, z) > 0) {
            let [x0, z0, x1, z1] = span.unwrap_or([x, z, x, z]);
            span = Some([x0.min(x), z0.min(z), x1.max(x), z1.max(z)]);
        }
    }
    let Some([x0, z0, x1, z1]) = span else {
        return Vec::new();
    };
    let mut words = [x0, z0, x1 - x0 + 1, z1 - z0 + 1].map(|n| n as u32).to_vec();
    words.extend((z0..=z1).flat_map(|z| (x0..=x1).map(move |x| (x, z))).map(|(x, z)| at(x, z)));
    words
}
