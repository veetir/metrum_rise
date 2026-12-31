// SPDX-License-Identifier: GPL-3.0-or-later

//! The garbage the page shows and the bins its cars run into (`src/render/garbage_bins.ts` and
//! `src/ui/signs.ts` there), by the names of the game's own functions. Keys are words: a number of
//! the page's holds 53 bits.

use crate::nodes::sim::core::SimCore;
use crate::nodes::simulation_node::bins_api::{building_signs, yard_bins};
use godot::builtin::{Vector2, Vector3};
use serde_json::{Value, json};

/// Answers a question about bins, or `None` when it is about something else.
pub(super) fn answer(core: &mut SimCore, question: &[Value]) -> Result<Option<Value>, String> {
    let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(f64::NAN) as f32;
    let bin = || {
        let key = question.get(1).and_then(Value::as_str).ok_or("a key is a word")?;
        let place = question.get(2).and_then(Value::as_u64).ok_or("which bin?")?;
        let place = usize::try_from(place).map_err(|e| e.to_string())?;
        Ok::<_, String>((key.parse::<i64>().map_err(|e| e.to_string())?, place))
    };
    Ok(Some(match question[0].as_str().unwrap_or_default() {
        "get_building_signs" => json!(building_signs(core, number(1) as u32)),
        // The corner and the side of a square.
        "get_garbage_bins" => {
            let (bins, whole) = yard_bins(core, Vector2::new(number(1), number(2)), number(3));
            // The page runs no frames while the game is paused, and they plan the bins.
            if !whole && core.time.speed_multiplier <= 0.0 {
                core.plan_wanted_garbage();
            }
            let bins: Vec<Value> = (bins.into_iter())
                .map(|bin| {
                    let home = bin.home;
                    json!({
                        "key": bin.key.to_string(), "place": bin.place, "sacks": bin.sacks,
                        "at": [home.at.x, home.at.y, home.at.z], "yaw": home.yaw, "kind": home.kind as u8,
                        "tips": home.kind.tips_from(),
                        "fall": bin.fall.map(|f| [f.x, f.y, f.z, f.w]), "litter": bin.litter,
                    })
                })
                .collect();
            json!({ "bins": bins, "whole": whole })
        }
        // Whose, which, and the player's speed against it.
        "push_garbage_bin" => {
            let (key, place) = bin()?;
            core.prepare_site_queries();
            let fall = core.push_bin(key, place, Vector2::new(number(3), number(4)));
            json!(fall.map(|f| [f.at[0], f.at[1], f.at[2], f.yaw]))
        }
        "hold_garbage_bin" => {
            let (key, place) = bin()?;
            core.hold_bin(key, place, question.get(3).and_then(Value::as_bool).ok_or("held or not?")?);
            json!(true)
        }
        // The eye.
        "right_empty_bins" => json!(core.right_empty_bins(Vector3::new(number(1), number(2), number(3)))),
        _ => return Ok(None),
    }))
}
