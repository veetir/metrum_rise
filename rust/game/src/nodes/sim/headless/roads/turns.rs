// SPDX-License-Identifier: GPL-3.0-or-later

//! The turns and crossings of a standing junction, for its card: which lane may go into which
//! (`ROAD-94`, `ROAD-119`) and which arm has a crossing (`ROAD-74`), told and changed.

use super::super::super::core::SimCore;
use super::super::super::road_pockets::{base_section, bearing_out};
use super::super::super::road_tool::wording::{ReasonFacts, reason_text};
use super::{Roads, high};
use crate::simulation::network::lanes::vehicle_junctions::node_whitelists_vehicle_turns;
use crate::simulation::network::lanes::{
    Lane, LaneType, VehicleTurnRule, approach_lane_lacks_movement, default_vehicle_turns,
    vehicle_lane_leaves,
};
use crate::simulation::network::road_types::{RoadType, type_of};
use crate::simulation::network::roadbed::crossing_arm_eligible;
use godot::builtin::Vector3;
use serde_json::{Value, json};

const GONE: &str = "The roads here have changed";
const LAST: &str = "The last open turn stays open";
const NO_WAY: &str = "Cars cannot turn that way here";

fn place(p: Vector3) -> [f32; 3] {
    [p.x, p.z, p.y]
}

// The vehicle lanes of `node`'s arms that end or begin there.
fn lanes_at(core: &SimCore, node: u32) -> Vec<(&Lane, bool)> {
    let lanes = &core.transit_network.lane_system;
    let mut arms = core.region_graph.node_adjacency(node).to_vec();
    arms.sort_unstable();
    arms.dedup();
    (arms.iter())
        .filter_map(|edge| lanes.edge_lanes.get(edge))
        .flatten()
        .filter_map(|&id| lanes.lanes.get(id))
        .filter(|lane| lane.lane_type == LaneType::Vehicle && lane.geometry.len() > 1)
        .filter_map(|lane| {
            Some((lane, vehicle_lane_leaves(&core.region_graph, node, (lane.edge_id, lane.lane_idx))?))
        })
        .collect()
}

// Every turn a car can make at `node` now, with the way it takes.
fn open_turns(core: &SimCore, node: u32) -> Vec<(VehicleTurnRule, Vec<Vector3>)> {
    let lanes = &core.transit_network.lane_system.lanes;
    let mut turns = Vec::new();
    for (from, leaves) in lanes_at(core, node) {
        if leaves {
            continue;
        }
        for &next in &from.next_lanes {
            let way = &lanes[next];
            // Where the lanes meet there is no way between them.
            let (to, line) = match way.next_lanes.first() {
                Some(&to) if way.edge_id == usize::MAX => (&lanes[to], way.geometry.clone()),
                _ => (way, vec![from.geometry[from.geometry.len() - 1], way.geometry[0]]),
            };
            turns.push((((from.edge_id, from.lane_idx), (to.edge_id, to.lane_idx)), line));
        }
    }
    turns
}

/// What the card of the junction `node` is told besides its pockets: its lanes, the turns open
/// between them, whether the player has set those, and the arms that can have a crossing.
pub(super) fn told(core: &SimCore, node: u32, types: &[RoadType], out: &mut Value) {
    let graph = &core.region_graph;
    let node = graph.get_valid_node(node);
    let ruled = node_whitelists_vehicle_turns(graph, node as usize);
    let lanes: Vec<Value> = (lanes_at(core, node).iter())
        .map(|&(lane, leaves)| {
            let line = &lane.geometry;
            let last = line.len() - 1;
            let (at, on) = if leaves { (line[0], line[1] - line[0]) } else { (line[last], line[last] - line[last - 1]) };
            let far = on.x.hypot(on.z).max(1e-6);
            json!({
                "edge": lane.edge_id,
                "lane": lane.lane_idx,
                "in": !leaves,
                "at": place(at),
                "way": [on.x / far, on.z / far],
                "stuck": !leaves && approach_lane_lacks_movement(graph, node, ruled, lane.edge_id, lane.lane_idx),
            })
        })
        .collect();
    let turns: Vec<Value> = (open_turns(core, node).iter())
        .map(|((from, to), line)| json!({ "from": from, "to": to, "line": high(line) }))
        .collect();
    let mut arms = graph.node_adjacency(node).to_vec();
    arms.sort_unstable();
    arms.dedup();
    let crossings: Vec<Value> = (arms.iter())
        .filter(|&&edge| !graph.edge(edge).deleted && crossing_arm_eligible(graph, node, edge))
        .map(|&edge| {
            let arm = graph.edge(edge);
            let mut road = arm.physical_geometry.clone();
            if arm.start_node != node {
                road.reverse();
            }
            let (section, speed, lights, gravel) = base_section(arm);
            json!({
                "edge": edge,
                "bearing": bearing_out(&road),
                "name": type_of(types, section, speed, lights, gravel)
                    .map_or_else(|| section.base_name(), |kind| kind.name.clone()),
                "on": core.has_crosswalk_internal(node, edge as i32),
            })
        })
        .collect();
    out["lanes"] = lanes.into();
    out["turns"] = turns.into();
    out["ruled"] = ruled.into();
    out["crossings"] = crossings.into();
}

// The turns allowed at `node`: the player's, or else those every junction has.
fn allowed(core: &SimCore, node: u32) -> Vec<VehicleTurnRule> {
    let graph = &core.region_graph;
    if !node_whitelists_vehicle_turns(graph, node as usize) {
        return default_vehicle_turns(graph, node);
    }
    let mut turns: Vec<VehicleTurnRule> = (graph.node(node).lane_connections.iter())
        .flat_map(|(&from, targets)| targets.iter().map(move |&to| (from, to)))
        .filter(|&(from, to)| {
            vehicle_lane_leaves(graph, node, from) == Some(false) && vehicle_lane_leaves(graph, node, to) == Some(true)
        })
        .collect();
    turns.sort_unstable();
    turns.dedup();
    turns
}

// Opens or closes one turn and leaves the others as they are. A junction whose turns are then
// those it was made with has no rules again.
fn turn(core: &mut SimCore, node: u32, (from, to): VehicleTurnRule, open: bool) -> Result<bool, &'static str> {
    let graph = &core.region_graph;
    if vehicle_lane_leaves(graph, node, from) != Some(false) || vehicle_lane_leaves(graph, node, to) != Some(true) {
        return Err(GONE);
    }
    let mut turns = allowed(core, node);
    if turns.contains(&(from, to)) == open {
        return Ok(false);
    }
    if open {
        turns.push((from, to));
    } else {
        turns.retain(|&turn| turn != (from, to));
    }
    turns.sort_unstable();
    if turns.is_empty() {
        // No rule at all would open every turn.
        return Err(LAST);
    }
    let mut made = default_vehicle_turns(&core.region_graph, node);
    made.sort_unstable();
    core.set_vehicle_turns_internal(node, if turns == made { &[] } else { &turns });
    if open && !open_turns(core, node).iter().any(|&(turn, _)| turn == (from, to)) {
        core.undo_with_outcome();
        return Err(NO_WAY);
    }
    Ok(true)
}

impl Roads {
    /// Answers `["junction_turn", node, from edge, from lane, to edge, to lane, open]`,
    /// `["junction_reset", node]`, which takes the player's turns away, and `["junction_crossing",
    /// node, edge, on]`: whether it is so now, or why not.
    pub(super) fn turns(&mut self, core: &mut SimCore, what: &str, node: u32, question: &[Value]) -> Result<Value, String> {
        let number = |at: usize| question.get(at).and_then(Value::as_i64).ok_or("which lane?");
        let lane = |at: usize| -> Result<(usize, i8), String> {
            let edge = usize::try_from(number(at)?).map_err(|e| e.to_string())?;
            Ok((edge, i8::try_from(number(at + 1)?).map_err(|e| e.to_string())?))
        };
        let on = |at: usize| question.get(at).and_then(Value::as_bool).ok_or("on or off?");
        if node as usize >= core.region_graph.node_count() {
            return Ok(json!({ "done": false, "why": GONE }));
        }
        let node = core.region_graph.get_valid_node(node);
        let changed = match what {
            "junction_turn" => turn(core, node, (lane(2)?, lane(4)?), on(6)?).map_err(String::from),
            "junction_reset" => {
                let ruled = node_whitelists_vehicle_turns(&core.region_graph, node as usize);
                if ruled {
                    core.set_vehicle_turns_internal(node, &[]);
                }
                Ok(ruled)
            }
            "junction_crossing" => {
                let (edge, on) = (i32::try_from(number(2)?).map_err(|e| e.to_string())?, on(3)?);
                if core.has_crosswalk_internal(node, edge) == on {
                    Ok(false)
                } else if let Some(why) = core.preview_crosswalk_override_internal(node, edge, on) {
                    Err(reason_text(&why.reason, &ReasonFacts::default())
                        .unwrap_or_else(|| "This road cannot have a crossing here".into()))
                } else {
                    Ok(core.set_crosswalk_override_internal(node, edge, on))
                }
            }
            what => return Err(format!("unknown question {what}")),
        };
        // A turn taken back at once has touched the roads too.
        if matches!(&changed, Ok(true)) || changed.as_ref().is_err_and(|why| why == NO_WAY) {
            self.follow(core.finalize_network_render_products());
            self.standing = None;
        }
        Ok(match changed {
            Ok(_) => json!({ "done": true }),
            Err(why) => json!({ "done": false, "why": why }),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::super::orders;
    use super::*;
    use crate::nodes::sim::core::FRAME_DT_S;
    use crate::simulation::core::config::WorldConfig;
    use crate::simulation::economy::agents::{ACCESS_FREIGHT_BORDER_DESTINATION, ACCESS_PLAN_VALID, MODE_CAR, TRANSIT_NETWORK};
    use crate::simulation::network::types::TransitFlags;
    use std::collections::HashSet;

    fn city(roads: &[([(f32, f32); 2], i32)]) -> SimCore {
        let mut core = SimCore::new(WorldConfig::default());
        core.treasury.balance = 1.0e7;
        for &(points, lanes) in roads {
            let points = points.map(|(x, z)| Vector3::new(x, 0.0, z)).to_vec();
            assert!(core.add_road_internal(points, lanes, lanes).committed);
        }
        core.precompute_road_mesh_data();
        core
    }

    fn node_at(core: &SimCore, x: f32, z: f32) -> u32 {
        let graph = &core.region_graph;
        (0..graph.node_count() as u32)
            .find(|&node| graph.is_live_canonical_node(node) && graph.node(node).pos.distance_to(Vector3::new(x, 0.0, z)) < 1.0)
            .expect("a junction there")
    }

    // The edge of `node` that leads towards (x, z).
    fn arm(core: &SimCore, node: u32, x: f32, z: f32) -> usize {
        let graph = &core.region_graph;
        let at = graph.node(node).pos;
        let far = |edge: usize| {
            let (a, b) = (graph.edge(edge).start_node, graph.edge(edge).end_node);
            (graph.node(if a == node { b } else { a }).pos - at).normalized()
        };
        let to = (Vector3::new(x, 0.0, z) - at).normalized();
        let arms = graph.node_adjacency(node).iter().copied().filter(|&edge| !graph.edge(edge).deleted);
        arms.max_by(|&a, &b| far(a).dot(to).total_cmp(&far(b).dot(to))).unwrap()
    }

    fn told(core: &SimCore, node: u32) -> Value {
        Roads::default().junction_told(core, node)
    }

    fn ask(core: &mut SimCore, question: Value) -> Value {
        Roads::default().junction(core, question.as_array().unwrap()).unwrap()
    }

    fn undo(core: &mut SimCore) {
        assert_eq!(orders::undo(core, &mut Roads::default(), false)["done"], true);
    }

    fn turn_question(node: u32, turn: &Value, open: bool) -> Value {
        json!(["junction_turn", node, turn["from"][0], turn["from"][1], turn["to"][0], turn["to"][1], open])
    }

    // One turn is closed and the others stay; opened again the junction has no rules, and reset
    // and undo bring the same. The last turn, and a lane that is not there, are refused in words.
    #[test]
    fn a_turn_is_closed_alone_and_opened_again() {
        let mut core = city(&[([(-150.0, 0.0), (150.0, 0.0)], 1), ([(0.0, -150.0), (0.0, 150.0)], 1)]);
        let node = node_at(&core, 0.0, 0.0);
        let made = told(&core, node);
        let turns = made["turns"].as_array().unwrap().clone();
        assert_eq!((made["lanes"].as_array().unwrap().len(), turns.len(), &made["ruled"]), (8, 12, &json!(false)));
        for lane in made["lanes"].as_array().unwrap() {
            let (at, way) = (&lane["at"], &lane["way"]);
            let ahead = |axis: usize| at[axis].as_f64().unwrap() * way[axis].as_f64().unwrap();
            assert_eq!(ahead(0) + ahead(1) < 0.0, lane["in"] == true, "drives to the middle or away from it: {lane}");
        }

        let closed = turn_question(node, &turns[4], false);
        assert_eq!(ask(&mut core, closed.clone())["done"], true);
        let now = told(&core, node);
        let rest: Vec<_> = turns.iter().filter(|&turn| turn != &turns[4]).cloned().collect();
        assert_eq!((&now["turns"], &now["ruled"]), (&json!(rest), &json!(true)));
        assert_eq!(ask(&mut core, turn_question(node, &turns[4], true))["done"], true);
        assert_eq!(told(&core, node), made, "as it was made, and no rules");

        assert_eq!(ask(&mut core, closed.clone())["done"], true);
        undo(&mut core);
        assert_eq!(told(&core, node), made, "undone");
        assert_eq!(ask(&mut core, closed)["done"], true);
        assert_eq!(ask(&mut core, json!(["junction_reset", node]))["done"], true);
        assert_eq!(told(&core, node), made, "reset");

        // A turn no junction is made with: back the way one came.
        let (from, own) = (&turns[0]["from"], turns[0]["from"][0].clone());
        let back = (made["lanes"].as_array().unwrap().iter()).find(|lane| lane["edge"] == own && lane["in"] == false).unwrap();
        let back = json!({ "from": from, "to": [own, back["lane"]] });
        assert_eq!(ask(&mut core, turn_question(node, &back, true))["done"], true);
        assert_eq!(told(&core, node)["turns"].as_array().unwrap().len(), 13);

        for turn in &turns {
            assert_eq!(ask(&mut core, turn_question(node, turn, false))["done"], true);
        }
        let last = told(&core, node);
        assert_eq!(last["turns"].as_array().unwrap().len(), 1);
        assert_eq!(last["lanes"].as_array().unwrap().iter().filter(|lane| lane["stuck"] == true).count(), 3);
        assert_eq!(ask(&mut core, turn_question(node, &back, false)), json!({ "done": false, "why": LAST }));
        assert_eq!(told(&core, node), last);
        let nowhere = json!(["junction_turn", node, from[0], 5, turns[0]["to"][0], turns[0]["to"][1], true]);
        assert_eq!(ask(&mut core, nowhere)["why"], GONE);
        assert_eq!(ask(&mut core, json!(["junction_reset", 4_000_000]))["why"], GONE);
    }

    // The turns kept when one is closed are the ones the junction's lanes had, whatever its roads.
    #[test]
    fn the_turns_of_a_junction_without_rules_are_those_its_lanes_take() {
        for lanes in [[1, 1], [2, 1], [1, 3], [2, 2], [3, 2]] {
            for south in [0.0, 150.0] {
                let mut core = city(&[([(-150.0, 0.0), (150.0, 0.0)], lanes[0]), ([(20.0, -150.0), (0.0, south)], lanes[1])]);
                let node = node_at(&core, if south > 0.0 { 10.0 } else { 0.0 }, 0.0);
                let check = |core: &SimCore| {
                    let mut taken: Vec<_> = open_turns(core, node).into_iter().map(|(turn, _)| turn).collect();
                    let mut made = default_vehicle_turns(&core.region_graph, node);
                    taken.sort_unstable();
                    made.sort_unstable();
                    assert!(!made.is_empty());
                    assert_eq!(taken, made, "{lanes:?} lanes, south to {south}");
                };
                check(&core);
                let west = arm(&core, node, -150.0, 0.0);
                let end = core.region_graph.edge(west).end_node == node;
                if ask(&mut core, json!(["junction_change", west, end, true, false, 60.0]))["done"] == true {
                    check(&core);
                }
            }
        }
    }

    #[test]
    fn a_crossing_is_taken_away_and_comes_back() {
        let mut core = city(&[([(-150.0, 0.0), (150.0, 0.0)], 1), ([(0.0, -150.0), (0.0, 0.0)], 1)]);
        let node = node_at(&core, 0.0, 0.0);
        let made = told(&core, node);
        let crossings = made["crossings"].as_array().unwrap();
        assert_eq!(crossings.len(), 3);
        assert!(crossings.iter().all(|arm| arm["on"] == true));
        let edge = &crossings[1]["edge"];
        assert_eq!(ask(&mut core, json!(["junction_crossing", node, edge, false]))["done"], true);
        let on = |core: &SimCore| told(core, node)["crossings"].as_array().unwrap().iter().map(|arm| arm["on"] == true).collect::<Vec<_>>();
        assert_eq!(on(&core), [true, false, true]);
        undo(&mut core);
        assert_eq!(on(&core), [true; 3]);
        assert_eq!(ask(&mut core, json!(["junction_crossing", node, edge, false]))["done"], true);
        assert_eq!(ask(&mut core, json!(["junction_crossing", node, edge, true]))["done"], true);
        assert_eq!(on(&core), [true; 3]);
        let refused = ask(&mut core, json!(["junction_crossing", node, 4_000_000, true]));
        assert_eq!(refused["why"], "This road cannot have a crossing here");
    }

    // Lorries that planned to go straight on when that was open go round the block once it is
    // closed, and straight on again when it is open.
    #[test]
    fn cars_go_another_way_when_a_turn_is_closed() {
        let mut core = city(&[
            ([(-300.0, 0.0), (300.0, 0.0)], 1),
            ([(-100.0, 0.0), (-100.0, -100.0)], 1),
            ([(-100.0, -100.0), (100.0, -100.0)], 1),
            ([(100.0, -100.0), (100.0, 0.0)], 1),
        ]);
        let [west, fork, join, east] = [-300.0, -100.0, 100.0, 300.0].map(|x| node_at(&core, x, 0.0));
        let (way_in, straight) = (arm(&core, fork, -300.0, 0.0), arm(&core, fork, 300.0, 0.0));
        core.time.speed_multiplier = 1.0;
        // The edges a lorry with the old plan drives on from the west to the east.
        let drive = |core: &mut SimCore| -> HashSet<usize> {
            let lanes = &core.transit_network.lane_system;
            let lane = (lanes.edge_lanes[&way_in].iter().copied())
                .find(|&id| lanes.lanes[id].lane_type == LaneType::Vehicle && vehicle_lane_leaves(&core.region_graph, fork, (way_in, lanes.lanes[id].lane_idx)) == Some(false))
                .unwrap();
            let agents = &mut core.agents;
            let car = agents.spawn_housed_agent(usize::MAX, 0.0, 0.0);
            agents.transit_mode[car] = MODE_CAR;
            agents.transit[car] = TRANSIT_NETWORK;
            agents.current_path[car] = vec![west, fork, join, east];
            agents.current_path_index[car] = 1;
            agents.access_flags[car] = ACCESS_PLAN_VALID | ACCESS_FREIGHT_BORDER_DESTINATION;
            agents.freight_target_border_node[car] = east;
            agents.freight_shipment_id[car] = 1_000 + car as u64;
            agents.current_lane_id[car] = lane;
            agents.current_edge[car] = way_in;
            agents.current_node[car] = west;
            agents.lane_distance[car] = 5.0;
            let mut driven = HashSet::new();
            for _ in 0..60 * 200 {
                core.step_frame(FRAME_DT_S);
                let lane = core.agents.current_lane_id[car];
                if lane != usize::MAX {
                    driven.insert(core.transit_network.lane_system.lanes[lane].edge_id);
                } else if core.agents.current_node[car] == east {
                    return driven;
                }
            }
            panic!("never came out in the east, but drove {driven:?}");
        };
        assert!(drive(&mut core).contains(&straight));
        let turn = (open_turns(&core, fork).into_iter())
            .map(|(turn, _)| turn)
            .find(|(from, to)| (from.0, to.0) == (way_in, straight))
            .unwrap();
        let question = |open: bool| json!(["junction_turn", fork, turn.0.0, turn.0.1, turn.1.0, turn.1.1, open]);
        assert_eq!(ask(&mut core, question(false))["done"], true);
        let round = drive(&mut core);
        assert!(!round.contains(&straight), "{round:?}");
        assert!(round.contains(&arm(&core, fork, -100.0, -100.0)), "round the block: {round:?}");
        let route = |core: &SimCore| {
            let found = core.transit_network.cch_graph.find_path(west, east, usize::MAX, usize::MAX, &core.region_graph, TransitFlags::CAR);
            found.unwrap().2.len()
        };
        assert_eq!(route(&core), 6);
        assert_eq!(ask(&mut core, question(true))["done"], true);
        assert!(drive(&mut core).contains(&straight));
        assert_eq!(route(&core), 4);
    }

    // Rules live through a save, and through the roads of their junction being made wider, cut in
    // two and taken away; every undo brings the junction back as it was.
    #[test]
    fn rules_last_as_long_as_their_roads() {
        let mut core = city(&[([(-150.0, 0.0), (150.0, 0.0)], 1), ([(0.0, -150.0), (0.0, 150.0)], 1)]);
        let node = node_at(&core, 0.0, 0.0);
        let turns = told(&core, node)["turns"].as_array().unwrap().clone();
        assert_eq!(ask(&mut core, turn_question(node, &turns[4], false))["done"], true);
        let crossing = told(&core, node)["crossings"][0]["edge"].clone();
        assert_eq!(ask(&mut core, json!(["junction_crossing", node, crossing, false]))["done"], true);
        let ruled = told(&core, node);
        assert_eq!((&ruled["ruled"], ruled["turns"].as_array().unwrap().len()), (&json!(true), 11));

        let path = std::env::temp_dir().join(format!("turns-{}.sqlite", std::process::id()));
        core.save_game_settled(path.to_str().unwrap(), None).unwrap();
        let mut loaded = SimCore::new(WorldConfig::default());
        let read = loaded.load_game_internal(path.to_str().unwrap());
        std::fs::remove_file(&path).unwrap();
        read.unwrap();
        loaded.precompute_road_mesh_data();
        let again = told(&loaded, node_at(&loaded, 0.0, 0.0));
        for what in ["ruled", "lanes", "turns", "crossings"] {
            assert_eq!(again[what], ruled[what], "{what} after a load");
        }

        // A turn can still be changed at the junction, whatever was done to its roads.
        let stands = |core: &mut SimCore, what: &str| {
            for _ in 0..30 {
                core.step_frame(FRAME_DT_S);
            }
            let now = told(core, node);
            let lanes = now["lanes"].as_array().unwrap();
            for turn in now["turns"].as_array().unwrap() {
                for (end, comes) in [("from", true), ("to", false)] {
                    assert!(lanes.iter().any(|lane| json!([lane["edge"], lane["lane"]]) == turn[end] && lane["in"] == comes), "{what}: {turn}");
                }
            }
            let turn = now["turns"].as_array().unwrap().last().expect(what).clone();
            assert_eq!(ask(core, turn_question(node, &turn, false))["done"], true, "{what}");
            assert_eq!(told(core, node)["turns"].as_array().unwrap().len() + 1, now["turns"].as_array().unwrap().len(), "{what}");
            undo(core);
            assert_eq!(told(core, node)["turns"], now["turns"], "{what}, undone");
            now
        };
        core.time.speed_multiplier = 1.0;
        let east = arm(&core, node, 150.0, 0.0);
        let wide = Roads::default().change(&mut core, json!(["edge_change", east, "builtin:road_4l"]).as_array().unwrap()).unwrap();
        assert_eq!(wide["done"], true, "{wide}");
        let upgraded = stands(&mut core, "made wider");
        assert_eq!(upgraded["ruled"], true);
        undo(&mut core);
        assert_eq!(told(&core, node), ruled);

        assert!(core.add_road_internal(vec![Vector3::new(80.0, 0.0, -100.0), Vector3::new(80.0, 0.0, 100.0)], 1, 1).committed);
        core.finalize_network_render_products();
        let split = stands(&mut core, "cut in two");
        assert_eq!((&split["ruled"], split["turns"].as_array().unwrap().len()), (&json!(true), 11));
        undo(&mut core);
        assert_eq!(told(&core, node), ruled);

        let gone = orders::bulldoze(&mut core, &mut Roads::default(), 75.0, 0.0);
        assert_eq!(gone, json!({ "kind": "road", "deleted": true }));
        let removed = stands(&mut core, "a road taken away");
        assert_eq!(removed["ruled"], true);
        undo(&mut core);
        assert_eq!(told(&core, node), ruled);
    }
}
