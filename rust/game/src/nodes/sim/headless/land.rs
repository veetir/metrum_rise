// SPDX-License-Identifier: GPL-3.0-or-later

//! The page's hands on the land: the terrain brush, the planting brushes and the brush of land
//! types. Every rule and every change is the game's own; what they change comes as pieces.

use super::pieces::Pieces;
use super::roads::Roads;
use crate::nodes::sim::core::SimCore;
use crate::nodes::sim::editing::TerrainBrushMode;
use crate::nodes::simulation_node::vegetation_api::{hand, remove_at};
use godot::builtin::{Vector2, Vector3};
use serde_json::{Value, json};

/// Answers `question`. The terrain brush: `["land_at", x, z, radius, follow, seen]` says what it
/// would leave alone there, `["land_press", x, z, radius, mode, strength, follow, ax, ay, az, bx,
/// by, bz]` sets it down, `["land_work", x, z, radius, seconds, seen]` works on the way to a
/// place, `["land_release"]` keeps the stroke or says why it was undone. `seen` is the number of
/// the protected samples the page has. The others: `["plant_at" | "plant_set", x, z, option,
/// pick]`, `["plant_sow", x, z, radius, option, stroke]`, `["plant_clear", x, z, radius,
/// stroke]`, `["hedge_end", x, z]`, `["hedge_at" | "hedge_lay", x, z, x, z, option, stroke]`,
/// `["type_paint", x, z, radius, class, stroke]`, `["type_rest"]`.
pub(super) fn answer(core: &mut SimCore, roads: &mut Roads, pieces: &mut Pieces, question: &[Value]) -> Result<Value, String> {
    let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(f64::NAN) as f32;
    let whole = |at: usize| question.get(at).and_then(Value::as_i64).unwrap_or(-1);
    let on = |at: usize| question.get(at).and_then(Value::as_bool).unwrap_or(false);
    let place = Vector2::new(number(1), number(2));
    Ok(match question.first().and_then(Value::as_str).unwrap_or_default() {
        "land_at" => {
            core.game_terrain_roads_follow = on(4);
            brushed(core, place, number(3), whole(5))
        }
        "land_press" => {
            let mode = TerrainBrushMode::from_index(whole(4) as i32).ok_or("no such brush")?;
            core.game_terrain_roads_follow = on(6);
            let anchor = |at: usize| {
                let point = Vector3::new(number(at), number(at + 1), number(at + 2));
                if point.is_finite() { point } else { Vector3::ZERO }
            };
            core.begin_game_terrain_stroke(mode, place, number(3), number(5), anchor(7), anchor(10));
            json!(core.game_terrain_stroke.is_some())
        }
        "land_work" => {
            core.game_terrain_stroke_step(place, f64::from(number(4)));
            core.visit_game_terrain_visual_patches(|(x, z), _| pieces.shaped(x, z));
            pieces.under(place.x, place.y, number(3));
            brushed(core, place, number(3), whole(5))
        }
        "land_release" => {
            let before = core.road_tool_surface_generation;
            let changed = core.finish_game_terrain_stroke();
            if core.road_tool_surface_generation != before {
                roads.follow(core.finalize_network_render_products());
            }
            json!({ "changed": changed, "why": core.game_terrain_rejection.take() })
        }
        "plant_at" => match hand::plant_preview(core, place, whole(3), whole(4) as u32) {
            Ok((plant, why)) => json!({ "plant": plant, "why": why }),
            Err(why) => json!({ "why": why }),
        },
        "plant_set" => json!(hand::plant(core, place, whole(3), whole(4) as u32)),
        "plant_sow" => json!(hand::sow(core, place, number(3), whole(4), whole(5))),
        "plant_clear" => json!(remove_at(core, place, number(3), whole(4))),
        "hedge_end" => {
            let end = hand::hedge_end(core, place);
            json!([end.x, end.y])
        }
        "hedge_at" => json!(hand::hedge_preview(core, place, Vector2::new(number(3), number(4)), whole(5))),
        "hedge_lay" => json!(hand::hedge(core, place, Vector2::new(number(3), number(4)), whole(5), whole(6))),
        "type_paint" => {
            let class = u8::try_from(whole(4)).unwrap_or(u8::MAX);
            match core.paint_biome_internal(place, number(3), class, whole(5) as u64) {
                Ok(stamp) => json!({ "changed": stamp.changed, "why": 0 }),
                Err(why) => json!({ "changed": 0, "why": why as i32 }),
            }
        }
        "type_rest" => json!(core.end_biome_stroke_internal()),
        name => return Err(format!("no such question: {name}")),
    })
}

// What the brush meets at a place: the kinds of ground it leaves alone there, as bits, the height
// Flatten would take, how far the stroke has moved the ground, and the protected samples unless they are `seen`: from
// which sample, how many a side, and each one's kinds as a digit.
fn brushed(core: &mut SimCore, at: Vector2, radius: f32, seen: i64) -> Value {
    core.prepare_site_queries();
    let status = core.game_terrain_brush_status(at, radius, true);
    let mut said = json!({
        "status": status,
        "level": core.game_terrain_flatten_height_m(at),
        "moved": core.game_terrain_stroke.as_ref().map_or(0.0, |stroke| stroke.moved_m(&core.heightmap, at)),
    });
    let mask = &core.terrain_brush_protection;
    let revision = (mask.revision & 0x00ff_ffff) as i64;
    said["seen"] = revision.into();
    if revision != seen && mask.side != 0 {
        let samples: String = mask.samples.iter().map(|&kind| char::from_digit(u32::from(kind), 16).unwrap_or('f')).collect();
        said["kept"] = json!({ "at": mask.origin, "side": mask.side, "samples": samples });
    }
    said
}
