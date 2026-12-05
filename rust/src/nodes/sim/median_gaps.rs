// SPDX-License-Identifier: GPL-3.0-or-later

//! Automatic median gaps (`ROAD-144` round 1b): industrial and commercial paint along a divided
//! road opens the gaps its sites need to be reached from the far carriageway, in the paint
//! stroke's undo group.

use std::collections::BTreeMap;

use godot::prelude::Vector2;

use super::core::SimCore;
use super::zebra::{MEDIAN_GAP_MIN_END_M, takes_median_gap};
use crate::simulation::buildings::allocator::BuildingAllocator;
use crate::simulation::network::graph::RegionGraph;
use crate::simulation::network::validate::centreline;
use crate::simulation::zoning::{CellZoningEdit, ZoneType};

/// The farthest a painted frontage may lie, along its road, from a place where a car can turn
/// back (a junction, a dead end or a median gap) before the paint opens a gap. Matches a
/// 100 m urban median opening spacing.
pub(crate) const MEDIAN_GAP_REACH_M: f32 = 100.0;

/// How far past the last frontage it serves a gap opens, so a car leaving the site reaches it
/// without crossing the site's own access.
pub(crate) const MEDIAN_GAP_PAST_M: f32 = 15.0;

// The most road pieces a reach walk follows through degree-two nodes; a reach is a few pieces.
const REACH_WALK_PIECES: usize = 64;

/// The stations, ascending, where gaps open on a road piece of `length` metres whose painted
/// frontages lie at `stations` (ascending), with the nearest turn back place `beyond` metres past
/// each end (start, end; infinite when none is within reach). Every frontage ends within
/// [`MEDIAN_GAP_REACH_M`] of a turn back place where room allows; each gap keeps
/// [`MEDIAN_GAP_MIN_END_M`] from both ends. `O(stations)`.
pub(crate) fn plan_median_gaps(length: f32, stations: &[f32], beyond: [f32; 2]) -> Vec<f32> {
    let mut gaps: Vec<f32> = Vec::new();
    let (low, high) = (MEDIAN_GAP_MIN_END_M, length - MEDIAN_GAP_MIN_END_M);
    if high < low {
        return gaps;
    }
    let covered = |station: f32, gaps: &[f32]| {
        station + beyond[0] <= MEDIAN_GAP_REACH_M
            || length - station + beyond[1] <= MEDIAN_GAP_REACH_M
            || gaps
                .last()
                .is_some_and(|&gap| (station - gap).abs() <= MEDIAN_GAP_REACH_M)
    };
    let mut index = 0;
    while index < stations.len() {
        let first = stations[index];
        if covered(first, &gaps) {
            index += 1;
            continue;
        }
        // The frontages one reach on from the first share the gap, a little past the last.
        let last = stations[index..]
            .iter()
            .copied()
            .take_while(|&station| station <= first + MEDIAN_GAP_REACH_M)
            .last()
            .unwrap_or(first);
        let gap = (last + MEDIAN_GAP_PAST_M)
            .min(first + MEDIAN_GAP_REACH_M)
            .clamp(low, high);
        gaps.push(gap);
        index += 1;
    }
    gaps
}

/// The distance along the road from `node`, leaving it away from `edge`, to the nearest place a
/// car can turn back: a node that is not a plain degree-two pass-through, or a median gap.
/// Infinite past [`MEDIAN_GAP_REACH_M`]. `O(pieces walked)`, at most a fixed count.
fn reach_beyond(graph: &RegionGraph, mut node: u32, mut edge: usize) -> f32 {
    let mut walked = 0.0;
    for _ in 0..REACH_WALK_PIECES {
        if graph.live_node_connection_count(node) != 2 || graph.is_median_gap(node) {
            return walked;
        }
        let Some(&next) = graph
            .node_adjacency(node)
            .iter()
            .find(|&&id| id != edge && !graph.edge(id).deleted)
        else {
            return walked;
        };
        let record = graph.edge(next);
        walked += graph.calculate_length(centreline(record));
        if walked > MEDIAN_GAP_REACH_M {
            break;
        }
        node = if record.start_node == node {
            record.end_node
        } else {
            record.start_node
        };
        edge = next;
    }
    f32::INFINITY
}

impl SimCore {
    /// The painted frontage stations of `edit`'s industrial and commercial cells on roads that
    /// take a median gap, by road piece, ascending. Empty for any other paint.
    /// `O(changed cells * (frontages + road points))`.
    pub(crate) fn median_gap_frontages(&self, edit: &CellZoningEdit) -> BTreeMap<usize, Vec<f32>> {
        let mut stations: BTreeMap<usize, Vec<f32>> = BTreeMap::new();
        let profile = edit.paint.profile;
        if profile == 0
            || !matches!(
                self.zoning.profiles.zone_type_for_runtime_id(profile),
                ZoneType::Industrial | ZoneType::Commercial
            )
        {
            return stations;
        }
        let cells = &self.zoning.cells;
        for &(key, _) in &edit.paint.previous {
            let Some(frame) = cells.frame(key.grid) else {
                continue;
            };
            let centre = frame.corners(key.x, key.y).iter().sum::<glam::DVec2>() / 4.0;
            let centre = Vector2::new(centre.x as f32, centre.y as f32);
            for frontage in cells.frontages(key) {
                let Some(record) = self
                    .region_graph
                    .get_edge(frontage.edge)
                    .filter(|record| !record.deleted && takes_median_gap(record))
                else {
                    continue;
                };
                stations.entry(frontage.edge).or_default().push(
                    BuildingAllocator::project_point_to_polyline_s(centreline(record), centre),
                );
            }
        }
        for list in stations.values_mut() {
            list.sort_by(f32::total_cmp);
            list.dedup();
        }
        stations
    }

    /// Opens the median gaps a player-placed site at `building_idx` needs on a divided road it
    /// fronts, in one undo group of their own: a placement has no undo record, so an undo right
    /// after takes back only the gaps. The gaps opened. `O(road points)` plus the gaps' commits.
    pub(crate) fn open_median_gaps_for_site(&mut self, building_idx: usize) -> usize {
        let Some(building) = self.allocator.buildings.get(building_idx) else {
            return 0;
        };
        let edge = building.edge_idx;
        let Some(record) = self
            .region_graph
            .get_edge(edge)
            .filter(|record| !record.deleted && takes_median_gap(record))
        else {
            return 0;
        };
        let line = centreline(record);
        let length = self.region_graph.calculate_length(line);
        let centre = Vector2::new(building.center_x, building.center_y);
        let station = BuildingAllocator::project_point_to_polyline_s(line, centre);
        let half = 0.5 * f32::from(building.width_cells) * self.config.zone_cell_m;
        let stations = vec![
            (station - half).max(0.0),
            station,
            (station + half).min(length),
        ];
        let group = self.next_undo_group();
        self.undo_batch_group = Some(group);
        let opened = self.open_median_gaps(BTreeMap::from([(edge, stations)]));
        self.undo_batch_group = None;
        opened
    }

    /// Opens the gaps [`plan_median_gaps`] places for `frontages`, piece by piece, so each piece
    /// sees the gaps its neighbours opened. Within the caller's undo group. A gap the road refuses
    /// goes to the debug log; the paint keeps. The gaps opened.
    pub(crate) fn open_median_gaps(&mut self, frontages: BTreeMap<usize, Vec<f32>>) -> usize {
        let mut opened = 0;
        for (edge, stations) in frontages {
            let graph = &self.region_graph;
            let record = graph.edge(edge);
            if record.deleted || !takes_median_gap(record) {
                continue;
            }
            let length = graph.calculate_length(centreline(record));
            let beyond = [
                reach_beyond(graph, record.start_node, edge),
                reach_beyond(graph, record.end_node, edge),
            ];
            let gaps = plan_median_gaps(length, &stations, beyond);
            if gaps.is_empty() && length < 2.0 * MEDIAN_GAP_MIN_END_M {
                crate::debug_log!(
                    "road",
                    "median gap: piece {edge} of {length:.1} m too short for a gap"
                );
            }
            // Farthest first: a split keeps the piece's id on its first half.
            for station in gaps.into_iter().rev() {
                match self.add_median_gap(edge, station) {
                    Ok(_) => opened += 1,
                    Err(rejection) => crate::debug_log!(
                        "road",
                        "median gap: piece {edge} at {station:.1} m refused: {}",
                        rejection.reason
                    ),
                }
            }
        }
        opened
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FAR: [f32; 2] = [f32::INFINITY; 2];

    #[test]
    fn frontages_near_a_turn_back_place_open_no_gap() {
        assert!(plan_median_gaps(300.0, &[40.0, 260.0], [0.0, 0.0]).is_empty());
        assert!(plan_median_gaps(300.0, &[150.0], [0.0, 0.0]).len() == 1);
    }

    #[test]
    fn one_site_gets_one_gap_a_little_past_it() {
        assert_eq!(
            plan_median_gaps(400.0, &[150.0, 158.0, 166.0], FAR),
            [166.0 + MEDIAN_GAP_PAST_M]
        );
    }

    #[test]
    fn a_long_frontage_gets_gaps_a_reach_apart() {
        let stations: Vec<f32> = (0..50).map(|i| 40.0 + 8.0 * i as f32).collect();
        let gaps = plan_median_gaps(500.0, &stations, FAR);
        assert!(gaps.len() >= 2);
        for station in stations {
            assert!(
                gaps.iter()
                    .any(|gap| (gap - station).abs() <= MEDIAN_GAP_REACH_M),
                "{station} unserved by {gaps:?}"
            );
        }
        for pair in gaps.windows(2) {
            assert!(pair[1] - pair[0] > MEDIAN_GAP_REACH_M - MEDIAN_GAP_MIN_END_M);
        }
    }

    #[test]
    fn gaps_keep_clear_of_the_ends_and_a_short_piece_gets_none() {
        let gaps = plan_median_gaps(200.0, &[5.0, 195.0], FAR);
        assert!(
            gaps.iter()
                .all(|&gap| (MEDIAN_GAP_MIN_END_M..=200.0 - MEDIAN_GAP_MIN_END_M).contains(&gap))
        );
        assert!(plan_median_gaps(50.0, &[25.0], FAR).is_empty());
    }
}
