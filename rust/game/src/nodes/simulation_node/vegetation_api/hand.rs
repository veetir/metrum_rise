// SPDX-License-Identifier: GPL-3.0-or-later

//! The planting tools without Godot, for the web version: what [`SimulationNode`]'s functions of
//! the same purpose do, on the city itself.
//!
//! [`SimulationNode`]: super::super::SimulationNode

use super::placement::{
    PointAdd, add_pick_at, hedge_end_at, line_at, paint_at, plan_add_pick, plan_row,
    stamp_limit,
};
use super::{Plant, brush::preset, pack_species_variant, prepare_edit};
use crate::nodes::sim::core::SimCore;
use godot::builtin::Vector2;

/// A plant as a page's piece has it: x, height, z, yaw, scale, and species with variant.
pub(crate) type Lanes = [f32; 6];

fn lanes(plant: &Plant) -> Lanes {
    let kind = pack_species_variant(plant.species, plant.variant);
    [plant.x, 0.0, plant.z, plant.yaw, plant.scale, kind]
}

/// The one plant that [`plant`] would set at `pos`, with why it cannot stand there; an error when
/// there is none at all. The reasons are the numbers of the placement's `AddRefusal`.
pub(crate) fn plant_preview(core: &mut SimCore, pos: Vector2, option: i64, pick: u32) -> Result<(Lanes, Option<u8>), u8> {
    prepare_edit(core);
    let request = PointAdd::for_pick(core, pos, option).map_err(|why| why as u8)?;
    Ok(match plan_add_pick(core, request, pick, 2) {
        Ok((_, plant)) => (lanes(&plant), None),
        Err((why, plant)) => (lanes(&plant), Some(why as u8)),
    })
}

/// Sets the plant that [`plant_preview`] shows; whether it stands.
pub(crate) fn plant(core: &mut SimCore, pos: Vector2, option: i64, pick: u32) -> bool {
    add_pick_at(core, pos, option, pick, 2)
}

/// One touch of the planting brush: how many plants came.
pub(crate) fn sow(core: &mut SimCore, pos: Vector2, radius: f32, option: i64, stroke: i64) -> usize {
    paint_at(core, pos, radius, option, stroke, stamp_limit(option, radius))
}

/// Where the end of a hedge drawn at `pos` comes to: on a hedge close by, or there.
pub(crate) fn hedge_end(core: &SimCore, pos: Vector2) -> Vector2 {
    hedge_end_at(core, pos)
}

/// The pieces of the hedge that [`hedge`] would lay.
pub(crate) fn hedge_preview(core: &mut SimCore, from: Vector2, to: Vector2, option: i64) -> Vec<Lanes> {
    prepare_edit(core);
    let Some(preset) = preset(option).filter(|preset| preset.is_hedge()) else {
        return Vec::new();
    };
    plan_row(&*core, preset, from, to, [true, true], None).iter().map(|(_, plant)| lanes(plant)).collect()
}

/// Lays a hedge; of how many pieces.
pub(crate) fn hedge(core: &mut SimCore, from: Vector2, to: Vector2, option: i64, stroke: i64) -> usize {
    line_at(core, from, to, option, stroke)
}
