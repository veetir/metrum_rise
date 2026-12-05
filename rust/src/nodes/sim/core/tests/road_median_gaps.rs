// SPDX-License-Identifier: GPL-3.0-or-later

//! Median gaps (`ROAD-144`): a hidden node that opens the median, lays no crossing and lets a car
//! on the innermost lane U-turn; one undoable edit that saves and loads.

use super::road_crosswalks::products;
use super::road_junction_spacing::graph_hash;
use super::*;
use crate::nodes::sim::core::road_commit::RoadCommitRequest;
use crate::nodes::sim::zebra::MEDIAN_GAP_MIN_END_M;
use crate::simulation::network::graph::{MedianStyle, RoadMedian};
use crate::simulation::network::types::VehicleFrontageAccess;
use crate::simulation::zoning::ZoneType;

const GRASS: RoadMedian = RoadMedian {
    style: MedianStyle::KerbedGrass,
    width_m: 3.0,
};
const PAINTED: RoadMedian = RoadMedian {
    style: MedianStyle::Painted,
    width_m: 1.0,
};

// A blank world with one straight 2 + 2 road from x = -150 to 150 carrying `median`; its edge.
fn divided_road(median: Option<RoadMedian>) -> (SimCore, usize) {
    let mut core = test_core();
    core.create_blank_world_internal(512.0, 512.0, 8.0, 0.0)
        .expect("blank world");
    core.treasury.balance = 1.0e9;
    core.benchmark_mode = false;
    let points = [-150.0, 150.0]
        .map(|x| {
            let flat = godot::prelude::Vector2::new(x, 0.0);
            Vector3::new(x, core.get_world_surface_height_internal(flat), 0.0)
        })
        .to_vec();
    let outcome = core.commit_road(
        RoadCommitRequest {
            points,
            fwd_lanes: 2,
            bkw_lanes: 2,
            snap_to_existing_roads: true,
            profile: crate::simulation::network::road_edit::RoadProfile::FollowGround,
            median,
            parking: crate::simulation::network::graph::RoadParking::NONE,
            attributes: crate::simulation::network::road_types::RoadAttributes::DEFAULT,
            preview: None,
        },
        std::time::Instant::now(),
        Default::default(),
    );
    assert!(outcome.committed, "{}", outcome.rejection);
    let edge = live_edges(&core)[0];
    (core, edge)
}

fn live_edges(core: &SimCore) -> Vec<usize> {
    (0..core.region_graph.edge_count())
        .filter(|&id| !core.region_graph.edge(id).deleted)
        .collect()
}

// Every vehicle connector at `node` as `(from lane, to lane)`.
fn connectors(core: &SimCore, node: u32) -> Vec<(&Lane, &Lane)> {
    let lanes = &core.transit_network.lane_system.lanes;
    let mut out = Vec::new();
    for (id, connector) in lanes.iter().enumerate() {
        if connector.edge_id != usize::MAX
            || connector.node_id != node as usize
            || connector.lane_type != LaneType::Vehicle
        {
            continue;
        }
        let to = &lanes[*connector
            .next_lanes
            .iter()
            .next()
            .expect("a connector's lane")];
        for from in lanes.iter().filter(|lane| lane.next_lanes.contains(&id)) {
            out.push((from, to));
        }
    }
    out
}

// Whether a lane runs beside the median: forward lane 0 or backward lane -1.
fn innermost(lane: &Lane) -> bool {
    matches!(lane.lane_idx, 0 | -1)
}

#[test]
fn a_gap_opens_the_median_with_inner_u_turns_and_no_crossing() {
    let (mut core, edge) = divided_road(Some(GRASS));
    let before = products(&mut core);
    let node = core.add_median_gap(edge, 150.0).expect("a gap mid-road");
    let graph = &core.region_graph;
    assert!(graph.is_median_gap(node));
    assert_eq!(graph.node(node).node_type, NodeType::MedianGap);
    assert_eq!(graph.live_node_connection_count(node), 2);
    assert!(graph.open_node_allows_u_turn(node));
    let mut crossings = 0;
    core.transit_network
        .roadbed
        .for_each_crossing(graph, node, |_, _| crossings += 1);
    assert_eq!(crossings, 0, "a gap lays no crossing");

    let turns = connectors(&core, node);
    let u_turns: Vec<_> = turns
        .iter()
        .filter(|(from, to)| from.edge_id == to.edge_id)
        .collect();
    assert_eq!(u_turns.len(), 2, "one U-turn each way");
    for (from, to) in &u_turns {
        assert!(
            innermost(from) && innermost(to),
            "inner lanes only: {} {} -> {} {}",
            from.is_fwd,
            from.lane_idx,
            to.is_fwd,
            to.lane_idx
        );
        assert_ne!(from.is_fwd, to.is_fwd);
    }
    // Through traffic keeps all four lanes, each joining its lane on the other half directly.
    assert_eq!(turns.len(), u_turns.len(), "no other connector");
    let lanes = &core.transit_network.lane_system.lanes;
    let halves = core.region_graph.node_adjacency(node).to_vec();
    let through = lanes
        .iter()
        .filter(|lane| lane.lane_type == LaneType::Vehicle && halves.contains(&lane.edge_id))
        .filter(|lane| {
            lane.next_lanes.iter().any(|&next| {
                let next = &lanes[next];
                halves.contains(&next.edge_id) && next.edge_id != lane.edge_id
            })
        })
        .count();
    assert_eq!(through, 4);
    assert_ne!(products(&mut core), before, "the median opens");
}

#[test]
fn undo_removes_a_gap_and_a_save_keeps_it() {
    let (mut core, edge) = divided_road(Some(GRASS));
    let before = graph_hash(&core);
    let node = core.add_median_gap(edge, 120.0).unwrap();
    let with_gap = graph_hash(&core);
    assert!(core.undo_action_internal());
    assert_eq!(graph_hash(&core), before, "undo restores the road");

    let node_again = core.add_median_gap(edge, 120.0).unwrap();
    assert_eq!(node_again, node);
    assert_eq!(graph_hash(&core), with_gap);
    let path = temp_save_path("median_gap");
    core.save_game_settled_at(path.to_str().unwrap(), None, 0)
        .unwrap();
    let mut loaded = test_core();
    loaded.load_game_internal(path.to_str().unwrap()).unwrap();
    let _ = std::fs::remove_file(&path);
    assert!(loaded.region_graph.is_median_gap(node));
    assert!(
        products(&mut loaded) == products(&mut core),
        "the load keeps the gap"
    );
}

#[test]
fn a_gap_needs_a_divided_road_and_room_from_its_ends() {
    let (mut core, edge) = divided_road(None);
    let unchanged = graph_hash(&core);
    assert_eq!(
        core.add_median_gap(edge, 150.0).unwrap_err().reason,
        "median_gap_not_divided"
    );
    let (mut divided, edge) = divided_road(Some(GRASS));
    for station in [
        MEDIAN_GAP_MIN_END_M - 1.0,
        300.0 - MEDIAN_GAP_MIN_END_M + 1.0,
    ] {
        assert_eq!(
            divided.add_median_gap(edge, station).unwrap_err().reason,
            "median_gap_near_junction"
        );
    }
    assert_eq!(graph_hash(&core), unchanged);
    assert!(
        divided.undo_stack.len() <= 1,
        "a refusal pushes no undo record"
    );
}

#[test]
fn a_painted_median_is_not_driven_over_but_opens_at_a_gap() {
    let (mut core, edge) = divided_road(Some(PAINTED));
    assert_eq!(
        core.region_graph
            .edge(edge)
            .effective_vehicle_frontage_access(),
        VehicleFrontageAccess::SameSideOnly
    );
    let before = products(&mut core);
    let node = core.add_median_gap(edge, 150.0).unwrap();
    assert!(core.region_graph.is_median_gap(node));
    let u_turns = connectors(&core, node)
        .into_iter()
        .filter(|(from, to)| from.edge_id == to.edge_id)
        .count();
    assert_eq!(u_turns, 2);
    assert_ne!(products(&mut core), before, "the hatching opens");
}

// Paints `zone` with a brush along the road's north side from x = -40 to 40; the painted cells.
fn paint_north_side(core: &mut SimCore, zone: ZoneType) -> usize {
    use crate::simulation::zoning::cells::CellSelectionShape;
    let profile = core
        .zoning
        .profiles
        .default_runtime_id_for_zone_type(zone)
        .expect("a default profile");
    let path: Vec<_> = (-40..=40)
        .step_by(8)
        .map(|x| glam::DVec2::new(f64::from(x), -20.0))
        .collect();
    let brush = CellSelectionShape::Brush { radius_m: 10.0 };
    let preview = core.preview_cell_selection_internal(brush, &path);
    assert!(!preview.selection.cells.is_empty(), "cells along the road");
    assert!(core.apply_cell_selection_internal(&preview, profile));
    core.zoning.cells.saved_cells().len()
}

fn gaps(core: &SimCore) -> Vec<u32> {
    (0..core.region_graph.node_count() as u32)
        .filter(|&node| core.region_graph.is_median_gap(node))
        .collect()
}

#[test]
fn industrial_paint_opens_a_gap_and_undo_takes_both_back() {
    let (mut core, _) = divided_road(Some(GRASS));
    let before = graph_hash(&core);
    let undo_depth = core.undo_stack.len();
    assert!(paint_north_side(&mut core, ZoneType::Industrial) > 0);
    let opened = gaps(&core);
    assert_eq!(
        opened.len(),
        1,
        "the middle 80 m is over 100 m from both ends"
    );
    let x = core.region_graph.node(opened[0]).pos.x;
    assert!((40.0..=55.0).contains(&x), "a little past the paint: {x}");
    paint_north_side(&mut core, ZoneType::Commercial);
    assert_eq!(gaps(&core), opened, "the gap serves the repaint too");
    assert!(core.undo_action_internal());

    assert!(core.undo_action_internal());
    assert_eq!(graph_hash(&core), before, "one undo removes the gap");
    assert_eq!(core.zoning.cells.saved_cells(), [], "and the paint");
    assert_eq!(core.undo_stack.len(), undo_depth);
}

#[test]
fn residential_paint_or_an_undivided_road_opens_no_gap() {
    let (mut core, _) = divided_road(Some(GRASS));
    let before = graph_hash(&core);
    assert!(paint_north_side(&mut core, ZoneType::Residential) > 0);
    assert_eq!(graph_hash(&core), before);

    let (mut plain, _) = divided_road(None);
    let before = graph_hash(&plain);
    assert!(paint_north_side(&mut plain, ZoneType::Commercial) > 0);
    assert_eq!(graph_hash(&plain), before);
}

#[test]
fn a_placed_farm_opens_a_gap_that_undo_alone_takes_back() {
    let (mut core, _) = divided_road(Some(GRASS));
    let id = register_test_asset(&mut core.allocator, "gap_farm", ZoneType::Industrial);
    let mut manifest = core.allocator.registry.get(&id).unwrap().manifest.clone();
    let building = manifest.building.as_mut().unwrap();
    building.placement_mode = PlacementMode::Explicit;
    building.economy_profile = Some("grain_farm_basic".into());
    building.field = Some(crate::assets::asset::BuildingFieldData {
        resource: "grain".into(),
        area_mode: "player_polygon".into(),
    });
    core.allocator
        .registry
        .register("test", manifest, String::new());
    let before = graph_hash(&core);
    let site = core
        .place_industry_building_internal(&id, 0.0, -20.0)
        .expect("the site places");
    let opened = gaps(&core);
    assert_eq!(opened.len(), 1, "a site mid-road gets one gap");
    assert!(
        core.region_graph.node(opened[0]).pos.x > 0.0,
        "past the site"
    );
    assert!(core.undo_action_internal());
    assert_eq!(graph_hash(&core), before, "undo takes back the gap");
    assert!(
        core.allocator.buildings.get(site).is_some(),
        "the site stays"
    );
}

// The painted median's marking vertices within `half_x` of x = 0 on the road's centre band.
fn hatching_near_middle(core: &mut SimCore, half_x: f32) -> usize {
    core.precompute_road_mesh_data();
    let mesh = core
        .transit_network
        .try_generate_mesh_data(&core.region_graph, &core.heightmap)
        .expect("current roadbed");
    mesh.marking_vertices
        .iter()
        .filter(|v| v.x.abs() < half_x && v.z.abs() < PAINTED.width_m * 0.5 + 0.2)
        .count()
}

#[test]
fn a_gap_stops_the_painted_hatching() {
    let (mut core, edge) = divided_road(Some(PAINTED));
    assert!(
        hatching_near_middle(&mut core, 3.0) > 0,
        "hatching mid-road"
    );
    core.add_median_gap(edge, 150.0).unwrap();
    assert_eq!(hatching_near_middle(&mut core, 3.0), 0, "the gap is open");
}
