// SPDX-License-Identifier: GPL-3.0-or-later

//! What is set on a standing road with one click: a zebra crossing, a roundabout in place of a
//! junction or on empty ground, and a turning circle at a road's end. The game's own edits; the
//! hover tries them on the preview's city, the click on the core's.

use super::super::super::core::{RoadRejection, SimCore};
use super::super::super::road_tool::wording::{NoticeFacts, ReasonFacts, reason_text};
use super::super::super::roundabouts::roundabout_site_at;
use super::super::super::zebra::ZebraPreview;
use super::super::orders;
use super::{LabelKind, LabelTone, Lots, Roads, flat, words};
use crate::simulation::network::roundabouts::{RoundaboutRequest, RoundaboutSite, circle_outline};
use crate::simulation::network::turning_circles::refused_lines;
use godot::builtin::Vector3;
use serde_json::{Value, json};

/// The stripes shown on a crossing: their width, their pitch and half their length, metres.
const STRIPE_M: f32 = 0.5;
const PITCH_M: f32 = 1.0;
const HALF_LONG_M: f32 = 1.25;
/// Half the length of the mark where an arm of a ring is cut, and half the width of a ring's line.
const CUT_M: f32 = 4.0;
const LINE_M: f32 = 0.4;

/// What the pointer shows: lines of `half` a width, and the words for it.
#[derive(Default)]
struct Mark {
    lines: Vec<Vec<Vector3>>,
    half: f32,
    say: String,
    bad: bool,
    lots: Lots,
    // Of a ring or a circle: its diameter with the range here, and its lanes, none for a circle.
    size: Option<([f32; 3], u8)>,
    removing: bool,
}

fn refused(rejection: &RoadRejection, fallback: &str) -> String {
    reason_text(&rejection.reason, &ReasonFacts::default()).unwrap_or_else(|| fallback.into())
}

// The stripes from kerb to kerb, as the zebra tool shows them.
fn stripes([from, to]: [Vector3; 2]) -> Vec<Vec<Vector3>> {
    let (dx, dz) = (to.x - from.x, to.z - from.z);
    let wide = dx.hypot(dz);
    if wide < STRIPE_M {
        return Vec::new();
    }
    let (ax, az) = (dx / wide, dz / wide);
    let count = ((wide + PITCH_M - STRIPE_M) / PITCH_M).floor();
    let margin = (wide - (count - 1.0) * PITCH_M) * 0.5;
    (0..count as usize)
        .map(|stripe| {
            let along = margin + stripe as f32 * PITCH_M;
            let (x, z) = (from.x + ax * along, from.z + az * along);
            [-HALF_LONG_M, HALF_LONG_M].map(|by| Vector3::new(x - az * by, from.y, z + ax * by)).to_vec()
        })
        .collect()
}

impl Roads {
    /// Answers `["mark_at" | "mark_click", "zebra" | "roundabout", x, y, z, lanes, circle, one,
    /// two]`: what a click there would do, or it is done. The last three are the diameters chosen
    /// for turning circles and for rings of one and two lanes, 0 for the size a place suggests.
    pub(in super::super) fn mark(&mut self, core: &mut SimCore, question: &[Value]) -> Result<Value, String> {
        self.catch_up(core)?;
        let number = |at: usize| question.get(at).and_then(Value::as_f64).unwrap_or(0.0) as f32;
        let point = Vector3::new(number(2), number(3), number(4));
        let zebra = question.get(1).and_then(Value::as_str) == Some("zebra");
        let chosen = [number(6), number(7), number(8)];
        let lanes = (number(5) as u8).max(1);
        let click = question.first().and_then(Value::as_str) == Some("mark_click");
        let mut done = false;
        if click {
            let refusal = if zebra {
                core.edit_zebra(point).err()
            } else {
                let view = core.roundabout_site_at(point, lanes);
                let diameter_m = sized(view.site, view.lanes, chosen, [view.min_diameter_m, view.max_diameter_m, view.default_diameter_m])[0];
                if core.place_roundabout_internal(RoundaboutRequest { site: view.site, diameter_m }) {
                    None
                } else {
                    // The hover below says why.
                    Some(RoadRejection::default())
                }
            };
            done = refusal.is_none();
            if done {
                self.follow(core.finalize_network_render_products());
                self.standing = None;
                self.catch_up(core)?;
            }
        }
        let mark = if zebra { self.zebra(point)? } else { self.ring(core, point, lanes, chosen)? };
        Ok(json!({
            "done": done,
            "bad": mark.bad,
            "say": mark.say,
            "lines": mark.lines.iter().map(|line| flat(line)).collect::<Vec<_>>(),
            "half": mark.half,
            "lots": mark.lots,
            "size": mark.size.map(|([diameter, min, max], lanes)| json!({ "diameter": diameter, "min": min, "max": max, "lanes": lanes })),
            "removing": mark.removing,
        }))
    }

    fn zebra(&self, point: Vector3) -> Result<Mark, String> {
        let shared = self.shared.as_ref().ok_or("no roads yet")?;
        let mut context = shared.context.lock().map_err(|e| e.to_string())?;
        context.land = shared.land();
        let ZebraPreview { pose, removing, rejection } = context.road_edit_site().preview_zebra(point);
        let say = match &rejection {
            Some(why) => refused(why, "Point at a road"),
            None if removing => "Remove crossing".into(),
            None => "Add crossing".into(),
        };
        let lines = pose.map(|(kerbs, _)| stripes(kerbs)).unwrap_or_default();
        Ok(Mark { lines, half: STRIPE_M * 0.5, say, bad: rejection.is_some(), removing, ..Default::default() })
    }

    fn ring(&self, core: &SimCore, point: Vector3, lanes: u8, chosen: [f32; 3]) -> Result<Mark, String> {
        let shared = self.shared.as_ref().ok_or("no roads yet")?;
        let mut context = shared.context.lock().map_err(|e| e.to_string())?;
        context.land = shared.land();
        let view = roundabout_site_at(&context.replica, point, lanes);
        let size = sized(view.site, view.lanes, chosen, [view.min_diameter_m, view.max_diameter_m, view.default_diameter_m]);
        let diameter_m = size[0];
        let mut mark = Mark { half: LINE_M, ..Default::default() };
        let (cost, houses) = if let RoundaboutSite::End(node) = view.site {
            mark.size = Some((size, 0));
            let tried = context.road_edit_site().try_turning_circle(node, diameter_m).map(|tried| tried.verdict());
            match tried {
                Ok(verdict) => {
                    mark.lines = vec![verdict.rim, verdict.walk];
                    mark.lots = orders::outlines(core, &verdict.take.built);
                    (verdict.cost, verdict.take.buildings.len())
                }
                Err(why) => {
                    mark.lines = refused_lines(&context.replica, node, diameter_m).map(Vec::from).into();
                    mark.say = refused(&why, "The turning circle cannot be placed here");
                    mark.bad = true;
                    return Ok(mark);
                }
            }
        } else {
            mark.size = Some((size, view.lanes));
            let centre = match view.site {
                RoundaboutSite::Ground { centre, .. } => centre,
                RoundaboutSite::Junction(node) | RoundaboutSite::End(node) => context.replica.node(node).pos,
            };
            let request = RoundaboutRequest { site: view.site, diameter_m };
            let tried = context.road_edit_site().try_roundabout_edit(request).map(|tried| tried.verdict());
            match tried {
                Ok(verdict) => {
                    mark.lines = vec![verdict.ring.to_vec()];
                    for (_, cut) in &verdict.arms {
                        let (x, z) = (cut.z - centre.z, centre.x - cut.x);
                        let by = CUT_M / x.hypot(z).max(0.001);
                        mark.lines.push([-by, by].map(|by| Vector3::new(cut.x + x * by, cut.y, cut.z + z * by)).to_vec());
                    }
                    mark.lots = orders::outlines(core, &verdict.take.built);
                    (verdict.cost, verdict.take.buildings.len())
                }
                Err(why) => {
                    mark.lines = vec![circle_outline(centre, diameter_m, view.lanes).to_vec()];
                    mark.say = refused(&why, "The roundabout cannot be placed here");
                    mark.bad = true;
                    return Ok(mark);
                }
            }
        };
        let name = if mark.size.is_some_and(|(_, lanes)| lanes == 0) { "Turning circle" } else { "Roundabout" };
        mark.say = format!("{name} {diameter_m:.0} m  {}", words(LabelKind::Cost, cost.into(), LabelTone::Normal, &NoticeFacts::default()));
        if houses > 0 {
            mark.say += &format!("  demolishes {houses} building{}", if houses == 1 { "" } else { "s" });
        }
        Ok(mark)
    }
}

// The diameter to build at a site, within its range, which follows it: the chosen one for its
// kind, else the one it suggests.
fn sized(site: RoundaboutSite, lanes: u8, chosen: [f32; 3], [min, max, suggested]: [f32; 3]) -> [f32; 3] {
    let kind = if matches!(site, RoundaboutSite::End(_)) { 0 } else { usize::from(lanes.clamp(1, 2)) };
    let wanted = if chosen[kind] > 0.0 { chosen[kind] } else { suggested };
    [wanted.min(max).max(min), min, max]
}
