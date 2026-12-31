// SPDX-License-Identifier: GPL-3.0-or-later

//! A standing road, for its card: which one a ray meets, what it is, and its change to another
//! type in place (`ROAD-80`, `ROAD-101`), tried and then done as the Road Properties window does.

use super::super::super::core::{RoadRejection, SimCore, polyline_length_m};
use super::super::super::road_tool::intent::type_spec;
use super::super::super::road_tool::measure::RoadTypeSpec;
use super::super::super::road_tool::wording::{ReasonFacts, reason_text};
use super::super::orders;
use super::{Roads, flat};
use crate::simulation::network::road_types::{RoadAttributes, RoadCrossSection, RoadType, type_of};
use crate::simulation::network::roadbed::visual_roadbed_half_width_m;
use crate::simulation::network::validate::centreline;
use godot::builtin::Vector3;
use serde_json::{Value, json};

fn told(core: &SimCore, id: usize, types: &[RoadType]) -> Value {
    let Some(edge) = core.region_graph.get_edge(id).filter(|edge| !edge.deleted) else {
        return Value::Null;
    };
    let section = RoadCrossSection::of_edge(edge);
    let speed = RoadAttributes::speed_kmh_of(edge.speed_limit);
    let kind = type_of(types, section, speed, !edge.no_street_lights, edge.gravel);
    let line = centreline(edge);
    // The road is drawn as wide to each side as its wider sidewalk, or a shoulder where it has none.
    let band = |right| if section.sidewalks.on_lateral(right) { section.sidewalk_widths.on_lateral(right) } else { 0.75 };
    let uneven = if section.fwd_lanes + section.bkw_lanes > 0 { (band(false) - band(true)).abs() } else { 0.0 };
    json!({
        "edge": id,
        "type": kind.map(|kind| &kind.id),
        "name": kind.map_or_else(|| section.base_name(), |kind| kind.name.clone()),
        "lanes": [edge.fwd_lanes, edge.bkw_lanes],
        "width": edge.width,
        "walk": section.sidewalk_widths.widest_m(),
        "wide": visual_roadbed_half_width_m(edge) * 2.0 - uneven,
        "gravel": edge.gravel,
        "speed": speed,
        "long": polyline_length_m(line),
        "line": flat(line),
    })
}

impl Roads {
    /// Answers `["edge_at", from x, y, z, towards x, y, z]` and `["edge_told", edge]` with the
    /// road there (or the junction, [`Roads::junction_told`]), nothing for none, and `["edge_try" | "edge_change", edge, type]` with what
    /// making it that type means, or it is done.
    pub(in super::super) fn change(&mut self, core: &mut SimCore, question: &[Value]) -> Result<Value, String> {
        let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(0.0) as f32;
        let edge = question.get(1).and_then(Value::as_u64).and_then(|id| i32::try_from(id).ok()).unwrap_or(-1) as usize;
        let what = question.first().and_then(Value::as_str).unwrap_or_default();
        match what {
            "edge_at" => {
                let pick = core.pick_road_piece_internal(
                    Vector3::new(number(1), number(2), number(3)),
                    Vector3::new(number(4), number(5), number(6)),
                );
                if let Some(node) = pick.junction {
                    return Ok(self.junction_told(core, node));
                }
                return Ok(pick.edge.map_or(Value::Null, |edge| told(core, edge, &self.types())));
            }
            "edge_told" => return Ok(told(core, edge, &self.types())),
            _ => {}
        }
        let id = question.get(2).and_then(Value::as_str).unwrap_or_default();
        let types = self.types();
        let kind = types.iter().find(|kind| kind.id == id).ok_or("road_type_unknown")?;
        let RoadTypeSpec { fwd_lanes: fwd, bkw_lanes: bkw, median, parking, attributes, .. } = type_spec(kind)?;
        let verdict = core.preview_edge_cross_section_internal(edge as i32, fwd, bkw, median, parking, attributes);
        let mut done = false;
        if what == "edge_change" && verdict.is_ok() {
            done = core.set_edge_cross_section_internal(edge as i32, fwd, bkw, median, parking, attributes);
            if done {
                self.follow(core.finalize_network_render_products());
                self.standing = None;
            }
        }
        Ok(match verdict {
            Ok(verdict) => json!({
                "done": done,
                "cost": verdict.cost_delta,
                "gone": verdict.buildings_removed,
                "lasting": verdict.demolition_permanent,
                "lots": orders::outlines(core, &verdict.take.built),
            }),
            Err(RoadRejection { reason, .. }) => json!({
                "done": false,
                "why": reason_text(&reason, &ReasonFacts::default())
                    .unwrap_or_else(|| "This road cannot change its type".into()),
            }),
        })
    }
}
