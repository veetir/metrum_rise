// SPDX-License-Identifier: GPL-3.0-or-later

//! A kind of building's site as numbers, for a page that draws it itself (`metrum-web sites`). All of
//! it is in the frame of the lot, the street towards +Z.

use super::plan::{Plan, Thing};
use super::slice::{self, Model};
use crate::assets::MeshPart;
use crate::simulation::buildings::allocator::LotRect;
use glam::{Mat4, Vec2, Vec3};
use serde_json::{Value, json};
use std::path::Path;

/// Numbers of a box: its middle, its turn about the vertical, its size, then how far its +Z end is down.
pub(crate) const BOX: usize = 8;

// Every box is turned about Y, then about its own X: a beam lies along +Z.
fn box_of(at: Mat4) -> [f32; BOX] {
    let axes = [at.x_axis, at.y_axis, at.z_axis].map(|axis| axis.truncate());
    let [x, y, z] = axes.map(Vec3::length);
    let along = axes[0] / x;
    let c = at.w_axis;
    [c.x, c.y, c.z, along.x.atan2(along.z), z, y, x, -along.y.asin()]
}

fn round(v: f32) -> f64 {
    (f64::from(v) * 1000.0).round() / 1000.0
}

fn flat(points: &[Vec2]) -> Vec<f64> {
    points.iter().flat_map(|p| [round(p.x), round(p.y)]).collect()
}

fn name(thing: Thing) -> &'static str {
    match thing {
        Thing::Crane => "crane",
        Thing::Hut => "hut",
        Thing::HutOnHut => "huts",
        Thing::Digger => "digger",
        Thing::IdleDigger => "idle_digger",
        Thing::Van => "van",
        Thing::Car(_) => "car",
        Thing::Toilet => "toilet",
        Thing::Skip => "skip",
        Thing::Bricks => "bricks",
        Thing::Blocks => "blocks",
        Thing::Timber => "timber",
        Thing::Mixer => "mixer",
        Thing::Rebar => "rebar",
        Thing::Lamp => "lamp",
    }
}

// A pose that only turns about Y, and its size: x, y, z, turn, size along x.
fn stand(pose: Mat4) -> [f64; 5] {
    let x = pose.x_axis;
    let at = pose.w_axis;
    [round(at.x), round(at.y), round(at.z), round((-x.z).atan2(x.x)), round(x.truncate().length())]
}

// What stands about on `lot`, and its fence.
fn plot(lot: LotRect, plan: &Plan) -> Value {
    let things: Vec<_> = (plan.things.iter())
        .map(|thing| json!({ "is": name(thing.thing), "at": stand(thing.pose), "room": flat(&thing.room) }))
        .collect();
    json!({
        "lot": flat(&[lot.centre().into(), lot.size().into()]),
        "things": things,
        "fence": plan.fence.iter().map(|&panel| stand(panel)).collect::<Vec<_>>(),
        "sides": plan.fence_lines.iter().map(|side| flat(side)).collect::<Vec<_>>(),
        "walk": plan.walk.map(|ends| flat(&ends)),
        "gate": plan.gate.map(|at| flat(&[at])),
        "helper": plan.helper.map(|(at, yaw)| [round(at.x), round(at.y), round(yaw)]),
    })
}

/// What a page needs to draw the site of a building of `parts` at any stage on each of `lots`, and the
/// boxes that it counts: `BOX` numbers each, in the order the description names them.
pub(crate) fn export(dir: &Path, parts: &[MeshPart], front: [f32; 3], lots: &[LotRect]) -> (Value, Vec<f32>) {
    let model: Model = slice::build(dir, parts, front, lots[0]);
    let mut plots = vec![plot(lots[0], &model.plan)];
    plots.extend(lots[1..].iter().map(|&lot| plot(lot, &slice::build(dir, parts, front, lot).plan)));
    let mut boxes = Vec::new();
    let mut put = |list: &[Mat4]| {
        boxes.extend(list.iter().flat_map(|&at| box_of(at)));
        list.len()
    };
    let bars = put(&model.bars);
    let floors: Vec<_> = model.floors.iter().map(|f| [put(&f.slab), put(&f.band)]).collect();
    let lifts: Vec<_> = (model.lifts.iter())
        .map(|lift| json!({
            "boxes": [put(&lift.posts), put(&lift.rails), put(&lift.decks), put(&lift.sheets)],
            "lane": lift.lane.map(|ends| flat(&ends)),
        }))
        .collect();
    let about = json!({
        "top": round(model.top),
        "timber": model.timber,
        "middle": flat(&[model.middle]),
        "bars": bars,
        "floors": floors,
        "lifts": lifts,
        "plots": plots,
    });
    (about, boxes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_box_keeps_its_corners() {
        let site = slice::build("".as_ref(), &[], [0.0, 0.0, 1.0], LotRect::centred([3, 4], 10.0));
        let lift = &site.lifts[0];
        let pieces = [&site.bars, &site.floors[0].slab, &lift.posts, &lift.rails, &lift.decks, &lift.sheets];
        for &at in pieces.into_iter().flatten() {
            let [x, y, z, turn, wide, high, long, down] = box_of(at);
            let own = Mat4::from_translation(Vec3::new(x, y, z)) * Mat4::from_rotation_y(turn)
                * Mat4::from_rotation_x(down) * Mat4::from_scale(Vec3::new(wide, high, long));
            for corner in 0..8 {
                let side = |bit: i32| if corner >> bit & 1 == 0 { -0.5 } else { 0.5 };
                let meant = at.transform_point3(Vec3::new(side(0), side(1), side(2)));
                let near = (0..8).map(|other| {
                    let side = |bit: i32| if other >> bit & 1 == 0 { -0.5 } else { 0.5 };
                    own.transform_point3(Vec3::new(side(0), side(1), side(2))).distance(meant)
                }).fold(f32::MAX, f32::min);
                assert!(near < 0.002, "{at}: a corner is {near} m off");
            }
        }
    }
}
