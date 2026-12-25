// SPDX-License-Identifier: GPL-3.0-or-later

//! Junction priority and throughput on the real roadbed and movement pass.

use super::AgentSystem;
use crate::simulation::buildings::allocator::BuildingAllocator;
use crate::simulation::core::time::TimeSystem;
use crate::simulation::network::{TransitNetwork, graph::RegionGraph, lanes::LaneType};
use crate::simulation::network::roadbed::fixtures::hub_graph;
use godot::prelude::Vector2;

struct Hub {
    cars: AgentSystem,
    network: TransitNetwork,
    graph: RegionGraph,
    buildings: BuildingAllocator,
    time: TimeSystem,
}

impl Hub {
    fn new(arms: usize, main: bool) -> Self {
        let (mut graph, _) = hub_graph(&[0., 90., 180., 270.][..arms], (1, 1), false);
        if main {
            for road in [0, 2] {
                graph.edge_mut(road).fwd_lanes = 2;
                graph.edge_mut(road).bkw_lanes = 2;
                graph.edge_mut(road).width = 14.;
            }
        }
        let mut network = TransitNetwork::new();
        network.lane_system.rebuild(&mut graph);
        Self {
            cars: AgentSystem::new(), network, graph,
            buildings: BuildingAllocator::new(), time: TimeSystem::new(),
        }
    }

    fn add(&mut self, from: usize, to: usize, metres: f32) -> usize {
        let ls = &self.network.lane_system;
        let lane = ls.edge_lanes[&from].iter().copied().find(|&id| {
            let l = &ls.lanes[id];
            l.lane_type == LaneType::Vehicle && l.is_fwd == (self.graph.edge(from).end_node == 0)
                && l.next_lanes.iter().any(|&c| ls.lanes[ls.lanes[c].next_lanes[0]].edge_id == to)
        }).unwrap();
        let path = vec![from as u32 + 1, 0, to as u32 + 1];
        let id = self.cars.spawn_debug_car(path, ls, lane, Vector2::ZERO);
        self.cars.agents.lane_distance[id] = ls.lanes[lane].length - metres;
        self.cars.agents.speed[id] = 6.;
        id
    }

    fn step(&mut self) {
        self.cars.tick(&self.buildings, &mut self.network, &mut self.graph, 0.1, &self.time);
    }
}

#[test]
fn junction_busy_cross_and_tee_drain() {
    for arms in [3, 4] {
        let mut hub = Hub::new(arms, false);
        let mut trips = Vec::new();
        let mut last = 0;
        for tick in 0..3600 {
            if tick < 2400 && tick % 60 == 0 {
                for from in 0..arms {
                    let to = if arms == 3 && from == 1 { (tick / 60) % 2 * 2 } else { (from + 2) % 4 };
                    let car = hub.add(from, to, 65.);
                    trips.push((car, to, false));
                }
            }
            hub.step();
            for (car, to, done) in &mut trips {
                if !*done && hub.cars.agents.current_edge[*car] == *to {
                    last = tick;
                    *done = true;
                }
            }
            if tick >= 2400 && trips.iter().all(|t| t.2) {
                break;
            }
        }
        eprintln!("junction arms={arms} trips={} last tick={last}", trips.len());
        assert!(trips.iter().all(|t| t.2));
        // Same supply on the uncontrolled junctions, at 0.1 s per tick.
        let baseline = if arms == 3 { 2427 } else { 2420 };
        assert!(last * 7 <= baseline * 10, "less than 70% throughput");
    }
}

impl Hub {
    fn rectangle(&self, car: usize) -> (Vector2, Vector2) {
        use crate::simulation::network::lanes::geometry::agent_lane_position;
        let agents = &self.cars.agents;
        let lane = &self.network.lane_system.lanes[agents.current_lane_id[car]];
        let sample = |d| {
            let p = agent_lane_position(lane, d, None).unwrap();
            Vector2::new(p.x, p.z)
        };
        let d = agents.lane_distance[car];
        (sample(d), (sample(d + 0.1) - sample(d - 0.1)).normalized())
    }

    fn assert_separate(&self, a: usize, b: usize) {
        let (p, u) = self.rectangle(a);
        let (q, v) = self.rectangle(b);
        let reach = |axis: Vector2, dir: Vector2| {
            2.25 * dir.dot(axis).abs() + dir.cross(axis).abs()
        };
        assert!([u, v, Vector2::new(-u.y, u.x), Vector2::new(-v.y, v.x)]
            .iter().any(|&axis| (q - p).dot(axis).abs() >= reach(axis, u) + reach(axis, v) - 0.001),
            "overlap {a} at {p:?} {u:?} and {b} at {q:?} {v:?}");
    }

    fn through(&mut self, trips: &[(usize, usize, f32)]) -> Vec<usize> {
        for &(from, to, d) in trips {
            self.add(from, to, d);
        }
        let mut order = Vec::new();
        let mut passed = vec![false; trips.len()];
        for _ in 0..350 {
            self.step();
            for (i, &(_, to, _)) in trips.iter().enumerate() {
                if self.cars.agents.transit[i] == super::TRANSIT_INTERSECTION && !order.contains(&i) {
                    order.push(i);
                }
                passed[i] |= self.cars.agents.current_edge[i] == to;
                for j in 0..i {
                    if !passed[i] || !passed[j] {
                        self.assert_separate(i, j);
                    }
                }
            }
            if passed.iter().all(|&x| x) {
                return order;
            }
        }
        panic!("junction failed to drain {order:?}");
    }
}

#[test]
fn junction_rectangles_and_priority() {
    for delay in -20..=20 {
        let d = delay as f32 * 0.75;
        let order = Hub::new(4, false).through(&[(0, 2, 8. + d.max(0.)), (3, 1, 8. - d.min(0.))]);
        if delay == 0 {
            assert_eq!(order, [1, 0], "from the right");
        }
    }
    assert_eq!(Hub::new(4, true).through(&[(1, 3, 8.), (0, 2, 8.)]), [1, 0], "larger road");
    assert_eq!(Hub::new(4, false).through(&[(0, 1, 8.), (2, 0, 8.)]), [1, 0], "oncoming");
    assert_eq!(Hub::new(4, false).through(&[(0, 2, 8.), (3, 2, 8.)]), [1, 0], "merge");
    let order = Hub::new(4, false).through(&[(0, 2, 8.), (1, 3, 8.), (2, 0, 8.), (3, 1, 8.)]);
    assert_eq!(order.len(), 4);
    assert_eq!(order[0], 0);
}
