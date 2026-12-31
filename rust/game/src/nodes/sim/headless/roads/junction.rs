// SPDX-License-Identifier: GPL-3.0-or-later

//! A standing junction, for its card: the roads that come into it and their turn pockets
//! (`ROAD-95`), tried and then done as the Junction window does.

use super::super::super::core::{RoadRejection, SimCore};
use super::super::super::road_tool::wording::{ReasonFacts, reason_text};
use super::super::orders;
use super::{Roads, flat, turns};
use crate::simulation::network::pockets::{
    POCKET_BODY_DEFAULT_M, POCKET_BODY_MAX_M, POCKET_BODY_MIN_M, POCKET_BODY_STEP_M, PocketRequest,
};
use crate::simulation::network::road_types::{RoadType, type_of};
use crate::simulation::network::roadbed::EdgeEnd;
use serde_json::{Value, json};

fn words(reason: &str) -> String {
    reason_text(reason, &ReasonFacts::default()).unwrap_or_else(|| "No turn pocket fits here".into())
}

fn told(core: &SimCore, node: u32, types: &[RoadType]) -> Value {
    let arms = core.junction_pocket_arms_internal(node);
    if arms.is_empty() {
        return Value::Null;
    }
    let arms: Vec<Value> = arms
        .iter()
        .map(|arm| {
            let (section, speed, lights, gravel) = arm.base;
            let pocket = core.get_road_pocket_internal(arm.edge as i32, arm.end);
            json!({
                "edge": arm.edge,
                "end": arm.end == EdgeEnd::End,
                "bearing": arm.bearing_deg,
                "name": type_of(types, section, speed, lights, gravel)
                    .map_or_else(|| section.base_name(), |kind| kind.name.clone()),
                "left": pocket.is_some_and(|state| state.pocket.left()),
                "right": pocket.is_some_and(|state| state.pocket.right()),
                // Built in whole steps, but measured along the road: a length off its step is refused.
                "long": pocket.map(|state| (state.body_m / POCKET_BODY_STEP_M).round() * POCKET_BODY_STEP_M),
                "no_left": arm.view.left.err().map(words),
                "no_right": arm.view.right.err().map(words),
                "line": flat(&arm.view.road),
                "wide": arm.view.width_m,
            })
        })
        .collect();
    let at = core.get_node_pos_internal(node);
    let mut out = json!({
        "junction": node,
        "at": [at.x, at.z],
        "outline": flat(&core.junction_outline_internal(node)),
        "arms": arms,
        "lengths": [POCKET_BODY_MIN_M, POCKET_BODY_MAX_M, POCKET_BODY_STEP_M, POCKET_BODY_DEFAULT_M],
    });
    turns::told(core, node, types, &mut out);
    out
}

impl Roads {
    /// The junction `node` for its card, nothing where no car road comes in.
    pub(super) fn junction_told(&self, core: &SimCore, node: u32) -> Value {
        told(core, node, &self.types())
    }

    /// Answers `["junction_told", node]`, and `["junction_try" | "junction_change", edge, at its
    /// end, left, right, metres]` with what such a turn pocket means, or it is done. The turns and
    /// crossings are asked in `turns.rs`.
    pub(in super::super) fn junction(&mut self, core: &mut SimCore, question: &[Value]) -> Result<Value, String> {
        let what = question.first().and_then(Value::as_str).unwrap_or_default();
        let first = question.get(1).and_then(Value::as_u64).ok_or("junction_unknown")?;
        if what == "junction_told" {
            return Ok(self.junction_told(core, u32::try_from(first).map_err(|_| "junction_unknown")?));
        }
        if matches!(what, "junction_turn" | "junction_reset" | "junction_crossing") {
            return self.turns(core, what, u32::try_from(first).map_err(|_| "junction_unknown")?, question);
        }
        if what != "junction_try" && what != "junction_change" {
            return Err(format!("unknown question {what}"));
        }
        let yes = |at: usize| question.get(at).and_then(Value::as_bool).unwrap_or(false);
        let request = PocketRequest {
            edge: usize::try_from(first).map_err(|_| "junction_unknown")?,
            end: if yes(2) { EdgeEnd::End } else { EdgeEnd::Start },
            left: yes(3),
            right: yes(4),
            body_m: question.get(5).and_then(Value::as_f64).unwrap_or(f64::from(POCKET_BODY_DEFAULT_M)) as f32,
        };
        let verdict = core.preview_road_pocket_internal(request);
        let mut done = false;
        if what == "junction_change" && verdict.is_ok() {
            done = core.set_road_pocket_internal(request);
            if done {
                self.follow(core.finalize_network_render_products());
                self.standing = None;
            }
        }
        Ok(match verdict {
            Ok(verdict) => json!({
                "done": done,
                "cost": verdict.cost_delta,
                "gone": verdict.take.buildings.len(),
                "lots": orders::outlines(core, &verdict.take.built),
            }),
            Err(RoadRejection { reason, .. }) => json!({ "done": false, "why": words(&reason) }),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulation::core::config::WorldConfig;
    use godot::builtin::Vector3;

    // A crossing's rows, a pocket tried (nothing built), made, and taken away again; refusals
    // come in the player's words.
    #[test]
    fn a_junctions_card_tells_and_changes_its_pockets() {
        let mut core = SimCore::new(WorldConfig::default());
        core.treasury.balance = 1.0e7;
        // Not on whole metres, so that lengths measured along them are not either.
        for points in [[(-150.3, 7.1), (150.0, -7.1)], [(0.0, -150.0), (0.0, 150.0)]] {
            let points = points.map(|(x, z)| Vector3::new(x, 0.0, z)).to_vec();
            assert!(core.add_road_internal(points, 1, 1).committed);
        }
        core.precompute_road_mesh_data();
        let mut roads = Roads::default();
        let down = [json!("edge_at"), json!(0), json!(500), json!(0), json!(0), json!(-1), json!(0)];
        let told = roads.change(&mut core, &down).unwrap();
        let node = told["junction"].clone();
        assert!(node.is_u64(), "a ray on the crossing meets the junction, not a road: {told}");
        let bearings = |told: &Value| -> Vec<i64> {
            told["arms"].as_array().unwrap().iter().map(|arm| arm["bearing"].as_f64().unwrap().round() as i64).collect()
        };
        assert_eq!(bearings(&told), [0, 87, 180, 267]);
        assert_eq!((&told["arms"][3]["long"], &told["arms"][3]["left"]), (&Value::Null, &json!(false)));
        let mut ask = |core: &mut SimCore, what: &str, arm: &Value, left: bool, right: bool, long: f64| {
            let question = [json!(what), arm["edge"].clone(), arm["end"].clone(), json!(left), json!(right), json!(long)];
            roads.junction(core, &question).unwrap()
        };
        let west = told["arms"][3].clone();
        let tried = ask(&mut core, "junction_try", &west, true, false, 80.0);
        assert_eq!((&tried["done"], &tried["why"]), (&json!(false), &Value::Null));
        assert!(tried["cost"].as_f64().unwrap() > 0.0);
        let refused = ask(&mut core, "junction_change", &west, true, false, 300.0);
        assert_eq!((&refused["done"], &refused["why"]), (&json!(false), &json!("Road too short for a pocket here")));
        let again = |core: &SimCore| Roads::default().junction_told(core, node.as_u64().unwrap() as u32);
        assert_eq!(again(&core), told, "trying changes nothing");
        assert_eq!(ask(&mut core, "junction_change", &west, true, false, 80.0)["done"], true);
        let made = again(&core)["arms"][3].clone();
        assert_eq!((&made["left"], &made["right"]), (&json!(true), &json!(false)));
        assert_eq!(made["long"], 80.0, "on its step again, or the next change is refused");
        assert_eq!(made["name"], west["name"], "the road keeps its name");
        assert_eq!(ask(&mut core, "junction_change", &made, false, false, 80.0)["done"], true);
        assert_eq!(again(&core)["arms"][3]["long"], Value::Null);
        assert_eq!(Roads::default().junction_told(&core, u32::MAX), Value::Null);
    }
}
