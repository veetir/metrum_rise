// SPDX-License-Identifier: GPL-3.0-or-later

//! External road users. Sources replace their own snapshot. Project once per
//! tick through the road R-tree, then read the same sorted spans on all workers.

mod siren;

use super::{connector_turn_speed, lane_entry_slot_clear, occupied, occupancy::ring_entry_clear};
use crate::config::{IDM_S_MIN, LANE_WIDTH};
use crate::simulation::buildings::allocator::BuildingAllocator;
use crate::simulation::economy::agents::{AgentSystem, TRANSIT_NETWORK};
use crate::simulation::network::{TransitNetwork, graph::RegionGraph};
use crate::simulation::network::lanes::{Lane, LaneType, LaneSystem, geometry::agent_lane_position};
use godot::prelude::{Vector2, Vector3};

/// An oriented road vehicle moved by a controller outside the agent tick.
#[derive(Clone, Copy, Debug)]
pub struct RoadBody {
    /// Stable vehicle id, also used to ignore the caller in gap queries.
    pub id: u32,
    /// Centre of the vehicle in world metres.
    pub pos: Vector3,
    /// Unit forward vector in the XZ plane.
    pub dir: Vector2,
    /// Distance from the centre to either bumper in metres.
    pub half_length: f32,
    /// Distance from the centre to either side in metres.
    pub half_width: f32,
    /// Forward speed in metres per second.
    pub speed: f32,
    /// Whether the vehicle requests emergency priority.
    pub siren: bool,
}

/// Independent publishers of external vehicle positions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodySource {
    /// Local drive mode.
    Player,
    /// Fleet managed by service dispatch.
    Service,
}

#[derive(Clone, Copy)]
struct Span {
    lane: usize,
    body: RoadBody,
    d: f32,
    half: f32,
    side: f32,
    width: f32,
    along: f32,
}

impl Span {
    fn project(body: RoadBody, lane: &Lane, id: usize) -> Option<Self> {
        if lane.lane_type != LaneType::Vehicle || lane.geometry.len() < 2 {
            return None;
        }
        let point = Vector2::new(body.pos.x, body.pos.z);
        let d = BuildingAllocator::project_point_to_polyline_s(&lane.geometry, point);
        let p = agent_lane_position(lane, d, None)?;
        if (p.y - body.pos.y).abs() > 2. {
            return None;
        }
        let chord = agent_lane_position(lane, d + 0.1, None)?
            - agent_lane_position(lane, d - 0.1, None)?;
        let dir = Vector2::new(chord.x, chord.z).try_normalized()?;
        let delta = point - Vector2::new(p.x, p.z);
        let along = dir.dot(body.dir);
        let across = dir.cross(body.dir).abs();
        let half = along.abs() * body.half_length + across * body.half_width;
        let width = across * body.half_length + along.abs() * body.half_width;
        let side = dir.cross(delta);
        let d = d + dir.dot(delta);
        if d + half < 0. || d - half > lane.length || side.abs() > width + LANE_WIDTH * 0.5 {
            return None;
        }
        Some(Self { lane: id, body, d, half, side, width, along })
    }

    fn blocks(self, offset: f32) -> bool {
        (self.side - offset).abs() < self.width + 1.05
    }

    // Of two that overlap, as after a join, the one whose middle is ahead goes first: each would
    // wait for the other for ever otherwise.
    fn gap(self, d: f32, half: f32) -> f32 {
        if self.d + self.half <= d - half || self.d < d {
            return f32::MAX;
        }
        (self.d - self.half - d - half).max(0.)
    }
}

// A car leaves its yard only when a body on the lane is this far away in time, seconds.
const JOIN_S: f32 = 2.5;

/// Transient input and reusable traffic projection buffers.
#[derive(Default)]
pub(crate) struct RoadBodies {
    sources: [Vec<RoadBody>; 2],
    spans: Vec<Span>,
    passes: Vec<Pass>,
    guards: Vec<(usize, f32, f32)>,
    dirty: bool,
    sirens: siren::Sirens,
}

impl RoadBodies {
    fn on(&self, lane: usize) -> &[Span] {
        let start = self.spans.partition_point(|s| s.lane < lane);
        let rest = &self.spans[start..];
        &rest[..rest.partition_point(|s| s.lane == lane)]
    }

    fn project(&mut self, network: &TransitNetwork, graph: &RegionGraph) {
        let spans = &mut self.spans;
        spans.clear();
        let ls = &network.lane_system;
        for &body in self.sources.iter().flatten() {
            // Edge envelopes contain the centreline. Include the farthest
            // lane on an eight-lane road and the junction mouth.
            let extent = Vector3::splat(32. + body.half_length + body.half_width);
            graph.visit_edges_near_aabb(body.pos - extent, body.pos + extent, |edge| {
                let Some(ids) = ls.edge_lanes.get(&edge) else { return };
                for &id in ids {
                    let lane = &ls.lanes[id];
                    if lane.lane_type != LaneType::Vehicle {
                        continue;
                    }
                    if let Some(span) = Span::project(body, lane, id) {
                        spans.push(span);
                    }
                    for &turn in &lane.next_lanes {
                        let connector = &ls.lanes[turn];
                        if connector.edge_id == usize::MAX
                            && let Some(span) = Span::project(body, connector, turn)
                        {
                            spans.push(span);
                        }
                    }
                }
            });
        }
        spans.sort_unstable_by(|a, b| a.lane.cmp(&b.lane)
            .then_with(|| a.d.total_cmp(&b.d)).then(a.body.id.cmp(&b.body.id)));
        self.dirty = false;
    }

    /// Whether a vehicle of half length `half` may join `lane` at `d`: no body stands there or
    /// reaches the place within `JOIN_S`.
    pub(crate) fn join_clear(&self, lane: usize, d: f32, half: f32) -> bool {
        self.on(lane).iter().filter(|s| s.blocks(0.)).all(|s| {
            let room = s.half + half + IDM_S_MIN;
            let comes = if s.d < d { s.along.max(0.) * s.body.speed * JOIN_S } else { 0. };
            (s.d - d).abs() >= room + comes
        })
    }

    pub(crate) fn gap(&self, lane: usize, d: f32, half: f32, ignore: Option<u32>) -> f32 {
        self.on(lane).iter().filter(|s| Some(s.body.id) != ignore && s.blocks(0.))
            .map(|s| s.gap(d, half)).fold(self.guard_gap(lane, d, half), f32::min)
    }
}

impl AgentSystem {
    /// Replaces one controller's inputs, retained until the next call or load.
    pub fn set_road_bodies(&mut self, source: BodySource, bodies: &[RoadBody]) {
        let rows = &mut self.road_bodies.sources[source as usize];
        rows.clear();
        rows.extend_from_slice(bodies);
        self.road_bodies.dirty = true;
    }

    /// Free metres from the caller's front bumper. Excludes the caller's
    /// external vehicle id. An unobstructed lane returns `f32::MAX`.
    pub fn road_gap_ahead(
        &self, lane: usize, d: f32, half: f32, ignore: u32, network: &TransitNetwork,
    ) -> f32 {
        let Some(l) = network.lane_system.lanes.get(lane) else { return 0. };
        let agents = self.lane_buckets.get(lane).map_or(f32::MAX, |bucket| {
            let at = bucket.partition_point(|entry| entry.0 < d);
            bucket.get(at).map_or(f32::MAX, |&(x, _, h)| (x - d - h - half).max(0.))
        });
        let bodies = &self.road_bodies;
        let agents = agents.min(bodies.guard_gap(lane, d, half));
        if bodies.dirty {
            // The caller can publish and query before the next projection pass.
            return bodies.sources.iter().flatten().filter(|b| b.id != ignore)
                .filter_map(|&b| Span::project(b, l, lane)).filter(|s| s.blocks(0.))
                .map(|s| s.gap(d, half)).fold(agents, f32::min);
        }
        agents.min(bodies.gap(lane, d, half, Some(ignore)))
    }
}

impl RoadBodies {
    // At a mouth the caller's centre may still be on the approach. A body
    // centred on the turn itself is already committed.
    fn across(&self, id: usize, ls: &LaneSystem) -> bool {
        if self.dirty {
            let lane = &ls.lanes[id];
            return self.sources.iter().flatten().any(|&b| {
                Span::project(b, lane, id).is_some_and(|s| s.d >= 0. && s.blocks(0.))
            });
        }
        self.on(id).iter().any(|s| s.d >= 0. && s.blocks(0.))
    }

    pub(crate) fn holds_turn(&self, id: usize, ls: &LaneSystem) -> bool {
        if self.spans.is_empty() && !self.dirty {
            return false;
        }
        if self.across(id, ls) {
            return true;
        }
        let Some(turn) = ls.movement(id) else { return false };
        let speed = connector_turn_speed(&ls.lanes[id]);
        turn.conflicts.iter().any(|z| {
            let approach = ls.movement(z.other).unwrap().from;
            let lane = &ls.lanes[approach];
            if !self.dirty && self.sirens.approaching(approach) {
                return true;
            }
            let impending = |s: &Span| {
                s.along > 0. && s.blocks(0.) && s.body.speed > 0.
                    && (z.priority.is_lt() || s.body.siren)
                    && lane.length - s.d - s.half + z.there[0]
                        <= s.body.speed * (z.here[1] + 2.25) / speed
            };
            if self.dirty {
                self.sources.iter().flatten().filter_map(|&b| Span::project(b, lane, approach))
                    .any(|s| impending(&s))
            } else {
                self.on(approach).iter().any(impending)
            }
        })
    }
}

impl AgentSystem {
    /// Tests a service vehicle's entry against the current snapshot. This
    /// read-only query cannot reserve the turn on the caller's behalf.
    pub fn connector_may_enter(
        &self, connector: usize, half: f32, network: &TransitNetwork, graph: &RegionGraph,
    ) -> bool {
        let ls = &network.lane_system;
        let Some(lane) = ls.lanes.get(connector) else { return false };
        let buckets = &self.lane_buckets;
        if lane.edge_id != usize::MAX || lane.lane_type != LaneType::Vehicle
            || lane.next_lanes.is_empty()
            || (!buckets.is_empty() && (!lane_entry_slot_clear(connector, half, buckets)
                || !ring_entry_clear(connector, half, ls, buckets)))
            || occupied(connector, half, ls, buckets).is_some()
            || self.road_bodies.holds_turn(connector, ls)
        {
            return false;
        }
        let Some(turn) = ls.movement(connector) else { return true };
        let speed = connector_turn_speed(lane);
        for z in &turn.conflicts {
            let other = ls.movement(z.other).unwrap().from;
            let Some(&(d, car, h)) = buckets.get(other).and_then(|b| b.last()) else { continue };
            if z.priority.is_gt() || self.agents.current_lane_id[car] != other
                || self.planned_connector(car, network, graph) != Some(z.other)
                || !lane_entry_slot_clear(z.other, h, buckets)
                || occupied(z.other, h, ls, buckets).is_some()
            {
                continue;
            }
            let cap = connector_turn_speed(&ls.lanes[z.other]);
            let eta = (ls.lanes[other].length - d) / self.agents.speed[car].max(cap);
            if eta + (z.there[0] - h).max(0.) / cap <= (z.here[1] + half) / speed {
                return false;
            }
        }
        true
    }
}

// How much faster than the body a car passes it, m/s: a standing one at 18 km/h, so that a
// street between two junctions is long enough.
const PASS_GAIN_MS: f32 = 5.;
// What a car leaves free behind a body, more than behind another car.
const BODY_STAND_OFF_M: f32 = 1.2;

// A passing car keeps its route and its place in its home bucket. The
// opposing lane is in the reverse station frame, never a legal route hop.
struct Pass {
    car: crate::simulation::economy::agents::data::AgentHandle,
    render: u64,
    home: usize,
    borrowed: usize,
    body: u32,
    shift: f32,
    progress: f32,
    pace: f32,
    returning: bool,
    guard: (f32, f32),
}

impl Pass {
    fn offset(&self) -> f32 {
        let t = self.progress;
        self.shift * t * t * (3. - 2. * t)
    }
}

impl RoadBodies {
    pub(crate) fn active(&self) -> bool {
        !self.spans.is_empty() || !self.passes.is_empty()
    }

    pub(crate) fn changing_clear(&self, from: usize, to: usize, d: f32, half: f32, length: f32) -> bool {
        !self.sirens.corridor(from) && !self.sirens.corridor(to)
            && !self.passes.iter().any(|p| p.home == from || p.home == to || p.borrowed == to)
            && !self.on(to).iter().chain(self.on(from)).any(|s| {
                s.blocks(0.) && s.d + s.half >= d - half && s.d - s.half <= d + length + half
            })
    }

    fn passing(&self, lane: usize, render: u64) -> Option<&Pass> {
        let i = self.passes.binary_search_by_key(&lane, |p| p.home).ok()?;
        self.passes.get(i).filter(|p| p.render == render)
    }

    fn guard_gap(&self, lane: usize, d: f32, half: f32) -> f32 {
        self.guard(lane).filter(|&(_, end)| d - half <= end)
            .map_or(f32::MAX, |(start, _)| (start - d - half).max(0.))
    }

    fn guard(&self, lane: usize) -> Option<(f32, f32)> {
        let i = self.guards.binary_search_by_key(&lane, |g| g.0).ok()?;
        let (_, start, end) = self.guards[i];
        Some((start, end))
    }

    pub(crate) fn agent_gap(&self, lane: usize, render: u64, d: f32, half: f32) -> f32 {
        let pass = self.passing(lane, render);
        let mut gap = self.guard_gap(lane, d, half);
        for &s in self.on(lane) {
            if s.blocks(0.) && !pass.is_some_and(|p| p.body == s.body.id && !s.blocks(p.offset())) {
                gap = gap.min((s.gap(d, half) - BODY_STAND_OFF_M).max(0.));
            }
        }
        gap
    }

    fn update_passes(&mut self, agents: &mut AgentSystem, network: &TransitNetwork, graph: &RegionGraph, dt: f32) {
        let ls = &network.lane_system;
        let spans = &self.spans;
        self.passes.retain_mut(|p| {
            let Some(i) = agents.resolve_agent(p.car) else { return false };
            if agents.current_lane_id[i] != p.home || p.borrowed >= ls.lanes.len() {
                return false;
            }
            let rear = agents.lane_distance[i] - agents.lane_half_length_of(i);
            p.returning |= !spans.iter().any(|s| s.lane == p.home && s.body.id == p.body
                && rear < s.d + s.half + IDM_S_MIN);
            let step = dt / 2.;
            p.progress = (p.progress + if p.returning { -step } else { step }).clamp(0., 1.);
            p.progress > 0. || !p.returning
        });
        // The spans are sorted by lane, station and id. Reserve both lanes
        // together so a pair of opposed attempts cannot select each other.
        for &span in spans {
            let id = span.lane;
            let lane = &ls.lanes[id];
            if lane.edge_id == usize::MAX || !span.blocks(0.) || span.body.siren
                || self.sirens.corridor(id)
                || span.along * span.body.speed < 0.
                || self.passes.iter().any(|p| p.home == id || p.borrowed == id)
            {
                continue;
            }
            let bucket = &agents.lane_buckets[id];
            let at = bucket.partition_point(|&(d, _, _)| d < span.d);
            let Some(&(d, i, half)) = bucket[..at].last() else { continue };
            if agents.transit[i] != TRANSIT_NETWORK || agents.current_lane_id[i] != id
                || agents.lane_change_from_lane_id[i] != u32::MAX
                || agents.overtake_blocked_time_s[i] < super::lane_change::OVERTAKE_STUCK_TIME_S
                // A vehicle that cut in may stand against its bumper.
                || d + half > span.d - span.half + BODY_STAND_OFF_M
            {
                continue;
            }
            let edge = graph.edge(lane.edge_id);
            let limit = edge.speed_limit;
            let slow = span.body.speed * span.along;
            if limit - slow < super::OVERTAKE_MIN_SPEED_GAIN_MS || limit <= 0. {
                continue;
            }
            // Reserve room to move out, accelerate from rest, clear the
            // farther bumper and return. A later arrival sees the reservation.
            let pace = limit.min(slow + PASS_GAIN_MS);
            let clearance = span.d + span.half + half + IDM_S_MIN - d;
            let seconds = (clearance + pace * (4. + pace / crate::config::IDM_A_MAX)) / (pace - slow);
            let finish = span.d + span.half + 2. * half + seconds * slow + 2. * pace + IDM_S_MIN;
            if finish > super::lane_change_end(lane)
                || (agents.planned_detach_lane_id[i] as usize == id && agents.planned_detach_lane_d[i] < finish)
                || bucket.get(at).is_some_and(|&(x, _, h)| x - h < finish)
                || self.on(id).iter().any(|s| s.body.id != span.body.id
                    && s.d + s.half > d - half && s.d - s.half < finish)
            {
                continue;
            }
            let Some(others) = ls.edge_lanes.get(&lane.edge_id) else { continue };
            let candidate = others.iter().copied().filter_map(|other| {
                let target = &ls.lanes[other];
                let opposed = lane.is_fwd != target.is_fwd;
                if target.lane_type != LaneType::Vehicle || other == id
                    || (lane.lane_idx as i16 - target.lane_idx as i16).abs() != 1
                    || (opposed && edge.median.is_some())
                    || self.passes.iter().any(|p| p.home == other || p.borrowed == other)
                {
                    return None;
                }
                let shift = (target.lane_idx as f32 - lane.lane_idx as f32)
                    * if lane.is_fwd { LANE_WIDTH } else { -LANE_WIDTH };
                if span.blocks(shift) {
                    return None;
                }
                let target_d = |x| {
                    let p = agent_lane_position(lane, x, None)?;
                    Some(BuildingAllocator::project_point_to_polyline_s(&target.geometry, Vector2::new(p.x, p.z)))
                };
                let (a, b) = (target_d(d - half)?, target_d(finish)?);
                let (start, end) = (a.min(b), a.max(b));
                // Shorter on the inside of a bend, but not cut off where the lane ends.
                if end - start < 0.7 * (finish - d + half) {
                    return None;
                }
                let reach = start - limit * seconds;
                let cars = &agents.lane_buckets[other];
                let first = cars.partition_point(|&(x, _, h)| x + h < reach);
                if cars.get(first).is_some_and(|&(x, _, h)| x - h <= end)
                    || self.on(other).iter().any(|s| s.d + s.half >= reach && s.d - s.half <= end)
                {
                    return None;
                }
                Some((opposed, other, shift, start, end))
            }).min_by_key(|&(opposed, id, ..)| (opposed, id));
            if let Some((_, borrowed, shift, start, end)) = candidate {
                self.passes.push(Pass {
                    car: agents.agent_handle(i), render: agents.render_id[i],
                    home: id, borrowed, body: span.body.id, shift, progress: 0., pace,
                    returning: false, guard: (start, end),
                });
            }
        }
        self.passes.sort_unstable_by_key(|p| p.home);
        self.guards.clear();
        self.guards.extend(self.passes.iter().map(|p| (p.borrowed, p.guard.0, p.guard.1)));
        self.guards.sort_unstable_by_key(|g| g.0);
    }
}

impl AgentSystem {
    pub(crate) fn prepare_road_bodies(&mut self, network: &TransitNetwork, graph: &RegionGraph, dt: f32) {
        let mut traffic = std::mem::take(&mut self.road_bodies);
        traffic.project(network, graph);
        traffic.sirens.update(self, &network.lane_system, &traffic.spans, dt);
        traffic.update_passes(self, network, graph, dt);
        self.road_bodies = traffic;
    }

    /// The driver who waits close behind body `id` while the street before it is free: where their
    /// car is and for how many seconds they have been held. `O(bodies + log cars)`.
    pub fn driver_held_by(&self, id: u32, network: &TransitNetwork) -> Option<(Vector3, f32)> {
        const CLOSE_M: f32 = 8.;
        const FREE_M: f32 = 15.;
        (self.road_bodies.spans.iter())
            .filter(|s| s.body.id == id && s.blocks(0.) && s.body.speed.abs() < 0.5)
            .find_map(|s| {
                let bucket = self.lane_buckets.get(s.lane)?;
                let &(d, i, half) = bucket[..bucket.partition_point(|e| e.0 < s.d)].last()?;
                let lane = &network.lane_system.lanes[s.lane];
                (s.d - s.half - d - half < CLOSE_M
                    && self.agents.speed[i] < 0.5
                    && self.road_offset(i) == 0.
                    && lane.length - s.d - s.half > FREE_M
                    && self.road_gap_ahead(s.lane, s.d, s.half, id, network) > FREE_M)
                    .then_some((agent_lane_position(lane, d, None)?, self.agents.overtake_blocked_time_s[i]))
            })
    }

    /// What agent `i` has free before the bodies in its lane.
    #[cfg(test)]
    pub(crate) fn body_gap_of(&self, i: usize) -> f32 {
        let (lane, d) = (self.current_lane_id[i], self.lane_distance[i]);
        self.road_bodies.agent_gap(lane, self.render_id[i], d, self.lane_half_length_of(i))
    }

    /// Signed offset in metres to the right of the simulated travel direction.
    pub(crate) fn road_offset(&self, i: usize) -> f32 {
        let (lane, render) = (self.current_lane_id[i], self.render_id[i]);
        self.road_bodies.passing(lane, render)
            .map_or_else(|| self.road_bodies.sirens.offset(render, lane), Pass::offset)
    }
}
