// SPDX-License-Identifier: GPL-3.0-or-later

//! A new game lays its world's starting roads (`TERRAIN-99`): the road is there, joined to the
//! outside, free, with nothing to undo, and it is an ordinary road in the save.

use super::*;
use crate::simulation::network::types::NodeType;
use crate::simulation::vegetation::VegetationConfig;

fn bundled_world(name: &str) -> String {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../godot/bootstrap/worlds")
        .join(name)
        .to_str()
        .unwrap()
        .to_owned()
}

fn border_nodes(core: &SimCore) -> Vec<u32> {
    (0..core.region_graph.node_count() as u32)
        .filter(|&node| core.region_graph.node(node).node_type == NodeType::Border)
        .collect()
}

fn live_edges(core: &SimCore) -> usize {
    (0..core.region_graph.edge_count())
        .filter(|&edge| !core.region_graph.edge(edge).deleted)
        .count()
}

#[test]
fn a_new_game_on_the_lakeside_world_starts_with_a_connected_main_road() {
    let mut core = test_core();
    core.benchmark_mode = false;
    core.load_world_definition_internal(
        &bundled_world("lakeside.sqlite"),
        VegetationConfig::default(),
    )
    .expect("bundled world loads");
    // The world editor and the benchmarks load the land alone.
    assert_eq!(core.region_graph.edge_count(), 0);
    let balance = core.treasury.balance;

    assert_eq!(core.lay_starting_roads_internal(), 0, "no road is left out");
    core.finalize_network_render_products();

    let borders = border_nodes(&core);
    assert_eq!(borders.len(), 1, "one way in");
    let border = core.region_graph.node(borders[0]).pos;
    assert!(
        border.x < -1024.0,
        "the west road leaves the map: {border:?}"
    );
    // The border and the town end are in one connected road.
    let mut reached = HashSet::from([borders[0]]);
    let mut open = vec![borders[0]];
    while let Some(node) = open.pop() {
        for &edge in core.region_graph.node_adjacency(node) {
            let edge = core.region_graph.edge(edge);
            for next in [edge.start_node, edge.end_node] {
                if !edge.deleted && reached.insert(next) {
                    open.push(next);
                }
            }
        }
    }
    assert!(reached.iter().any(|&node| {
        let at = core.region_graph.node(node).pos;
        (at.x + 70.0).abs() < 1.0 && (at.z - 60.0).abs() < 1.0
    }));
    assert_eq!(
        core.treasury.balance, balance,
        "the road is part of the map"
    );
    assert!(core.undo_stack.is_empty());

    // The game's own save keeps it as any road and its format is unchanged by worlds.
    let path = std::env::temp_dir().join(format!("starting_roads_{}.sqlite", std::process::id()));
    core.save_game_internal(path.to_str().unwrap(), None)
        .expect("game saves");
    let mut loaded = test_core();
    loaded
        .load_game_internal(path.to_str().unwrap())
        .expect("game loads");
    std::fs::remove_file(&path).ok();
    assert_eq!(live_edges(&loaded), live_edges(&core));
    assert_eq!(border_nodes(&loaded).len(), 1);
}

#[test]
fn the_world_editor_writes_the_starting_roads_back() {
    let mut core = test_core();
    core.load_world_definition_internal(
        &bundled_world("lakeside.sqlite"),
        VegetationConfig::default(),
    )
    .expect("bundled world loads");
    let roads = core.world_starting_roads.clone();
    assert_eq!(roads.len(), 1);
    let path = std::env::temp_dir().join(format!("roads_editor_{}.sqlite", std::process::id()));
    core.save_world_definition_internal(path.to_str().unwrap(), "copy")
        .expect("world saves");
    core.load_world_definition_internal(&bundled_world("test.sqlite"), VegetationConfig::default())
        .expect("older world loads");
    assert!(core.world_starting_roads.is_empty());
    assert_eq!(core.lay_starting_roads_internal(), 0);
    assert_eq!(core.region_graph.edge_count(), 0);
    core.load_world_definition_internal(path.to_str().unwrap(), VegetationConfig::default())
        .expect("copy loads");
    std::fs::remove_file(&path).ok();
    assert_eq!(core.world_starting_roads, roads);
}
