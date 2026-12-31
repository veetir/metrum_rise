// SPDX-License-Identifier: GPL-3.0-or-later

//! Placing a building by hand for the page: what can be placed, where it would stand and what it
//! takes, and the placing itself, as the game's service building tool has them.

use super::industry;
use super::orders::outlines;
use crate::nodes::sim::core::SimCore;
use crate::nodes::simulation_node::SimulationNode;
use crate::simulation::agriculture::is_forest;
use crate::simulation::buildings::allocator::entrance::building_local_xz_basis;
use serde_json::{Value, json};

/// Every building that is placed by itself, with its class, its lot in cells and its price: the
/// city's services and the businesses, which are of the class of the land they need. `resource` is what
/// the land gives.
pub(super) fn list(core: &SimCore) -> Value {
    let registry = &core.allocator.registry;
    let mut ids: Vec<_> = (registry.qualified_ids())
        .filter_map(|id| Some((id, class(core, id)?)))
        .collect();
    ids.sort_unstable();
    (ids.into_iter())
        .filter_map(|(id, class)| {
            let manifest = &registry.get(id)?.manifest;
            let building = manifest.building.as_ref()?;
            Some(json!({
                "id": id, "name": manifest.display_name, "class": class, "icon": manifest.icon, "pictured": manifest.thumbnail.is_some(),
                "wide": building.lot_width_cells, "deep": building.lot_depth_cells,
                "price": core.explicit_building_build_cost(id),
                "resource": registry.industry_area_kind(id).map(|(_, resource)| resource),
            }))
        })
        .collect()
}

fn class<'a>(core: &'a SimCore, id: &str) -> Option<&'a str> {
    let registry = &core.allocator.registry;
    if is_service(core, id) {
        return registry.service_class(id);
    }
    registry.industry_area_kind(id).map(|(area, resource)| if is_forest(resource) { "forest" } else { area })
}

fn is_service(core: &SimCore, id: &str) -> bool {
    core.allocator.registry.is_city_service_asset(id)
}

/// Where the building `id` would stand for a click at a place, why not, and what it takes.
pub(super) fn preview(core: &mut SimCore, id: &str, x: f32, z: f32) -> Value {
    let (hover, words): (_, fn(_) -> _) = if is_service(core, id) {
        (core.get_service_building_placement_preview_internal(id, x, z), SimulationNode::service_placement_error_message)
    } else {
        (core.get_industry_building_placement_preview_internal(id, x, z), SimulationNode::industry_placement_error_message)
    };
    let price = core.explicit_building_build_cost(id);
    let hover = match hover {
        Ok(hover) => hover,
        Err(rejection) => return json!({ "good": false, "why": words(rejection), "price": price }),
    };
    let preview = &hover.preview;
    let front = (core.allocator.registry.get(id))
        .map_or([0.0, 0.0, 1.0], |entry| entry.manifest.building_frontage_forward());
    let (_, basis_z) = building_local_xz_basis(preview.facing_dir, front);
    let corners: Vec<_> = preview.corners.iter().map(|corner| [corner.x, corner.y]).collect();
    json!({
        "good": preview.valid, "why": preview.rejection.map(words), "price": price,
        "x": preview.center_2d.x, "y": preview.support_height_m, "z": preview.center_2d.y,
        "yaw": basis_z.x.atan2(basis_z.y), "corners": corners,
        "takes": hover.take.buildings.len(), "lots": outlines(core, &hover.take.built),
        "notes": hover.warnings,
    })
}

/// Places the building `id`; says why when it cannot, and what its area is drawn from when it needs one.
pub(super) fn place(core: &mut SimCore, id: &str, x: f32, z: f32) -> Value {
    let placed = if is_service(core, id) {
        core.place_service_building_internal(id, x, z).map_err(SimulationNode::service_placement_error_message)
    } else {
        core.place_industry_building_internal(id, x, z).map_err(SimulationNode::industry_placement_error_message)
    };
    let area = placed.as_ref().ok().map(|&index| industry::pending(core, index));
    json!({ "placed": placed.is_ok(), "why": placed.err(), "area": area })
}
