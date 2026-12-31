// SPDX-License-Identifier: GPL-3.0-or-later

//! What the page orders of the city, run between two frames as the game's own thread runs it
//! (`core/thread.rs`), and what it shows before.

use super::roads::Roads;
use crate::nodes::sim::core::SimCore;
use crate::nodes::sim::undo::UndoOutcome;
use crate::simulation::economy::agents::{BodySource, RoadBody};
use godot::builtin::{Vector2, Vector3};
use serde_json::{Value, json};
use std::collections::HashSet;

/// What a click would take away at a place, with the outlines of the lots that go with it;
/// `null` for nothing.
pub(super) fn bulldoze_target(core: &mut SimCore, x: f32, z: f32) -> Value {
    let Some((target, take)) = core.bulldoze_target_at(x, z) else {
        return Value::Null;
    };
    let points: Vec<_> = target.points.iter().map(|p| [p.x, p.z]).collect();
    let lots = outlines(core, &take.built);
    json!({
        "kind": target.kind.as_str(), "points": points, "width_m": target.width_m,
        "label": target.label, "demolish_count": take.buildings.len(), "lots": lots,
    })
}

/// The outlines of the lots `ids`, in metres.
pub(super) fn outlines(core: &SimCore, ids: &[u64]) -> Vec<Vec<[f64; 2]>> {
    (ids.iter())
        .filter_map(|&id| core.parcels.built().get(id))
        .map(|parcel| parcel.polygon.iter().map(|p| p.map(|mm| mm as f64 / 1000.0)).collect())
        .collect()
}

/// Takes away what is at a place; `null` when there is nothing.
pub(super) fn bulldoze(core: &mut SimCore, roads: &mut Roads, x: f32, z: f32) -> Value {
    let Some(target) = core.prepare_bulldoze_target(x, z) else {
        return Value::Null;
    };
    let kind = target.kind.as_str();
    let road = core.bulldoze_prepared_target_internal(target);
    if road == Some(true) {
        roads.follow(core.finalize_network_render_products());
    }
    json!({ "kind": kind, "deleted": road.is_some() })
}

fn handles(core: &SimCore) -> impl Iterator<Item = u64> + '_ {
    let allocator = &core.allocator;
    (0..allocator.buildings.len()).map(|index| allocator.building_handles.handle(index).to_bits())
}

/// Takes back the last edit, or with `redo` makes the last one taken back again.
pub(super) fn undo(core: &mut SimCore, roads: &mut Roads, redo: bool) -> Value {
    let before = core.road_tool_surface_generation;
    let stood: HashSet<u64> = handles(core).collect();
    let outcome = if redo { core.redo_with_outcome() } else { core.undo_with_outcome() };
    let done = outcome == UndoOutcome::Done;
    if done && core.road_tool_surface_generation != before {
        roads.follow(core.finalize_network_render_products());
    }
    // The journal of ground edits, which the pieces are made by, does not see a lot come back.
    let back: Vec<_> = handles(core).enumerate().filter(|(_, handle)| !stood.contains(handle))
        .filter_map(|(index, _)| core.allocator.site_change(index))
        .collect();
    core.record_graded_site_edit(&back, false);
    json!({ "done": done, "why": outcome.refusal_text(redo) })
}

/// Tells the traffic where the player is and what they left standing: after the question's name eight
/// numbers each: x, y, z, the yaw, half the length, half the width, the speed and whether a siren is on.
/// The first is who the traffic goes round and honks at (`road_bodies_api.rs`).
pub(super) fn player_here(core: &mut SimCore, question: &[Value]) {
    let numbers: Vec<f32> = question[1..].iter().map(|n| n.as_f64().unwrap_or(0.0) as f32).collect();
    let bodies: Vec<RoadBody> = (numbers.as_chunks::<8>().0.iter().zip(0..))
        .map(|(&[x, y, z, yaw, half_length, half_width, speed, siren], nth)| RoadBody {
            id: u32::MAX - nth,
            pos: Vector3::new(x, y, z),
            dir: Vector2::new(-yaw.sin(), -yaw.cos()),
            half_length,
            half_width,
            speed,
            siren: siren > 0.0,
        })
        .collect();
    core.agents.set_road_bodies(BodySource::Player, &bodies);
}
