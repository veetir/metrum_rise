// SPDX-License-Identifier: GPL-3.0-or-later

//! Drive mode publishes only its latest pose. This mailbox never takes the core lock.

use super::*;
use crate::simulation::economy::agents::RoadBody;

#[godot_api(secondary)]
impl SimulationNode {
    /// Publishes the player's footprint in metres and the drive-mode yaw in radians.
    #[func]
    pub fn set_player_vehicle(
        &self, pos: Vector3, heading: f32, half_length: f32, half_width: f32, speed: f32, siren: bool,
    ) {
        let (s, c) = heading.sin_cos();
        let body = RoadBody {
            id: u32::MAX, pos, dir: Vector2::new(-s, -c),
            half_length, half_width, speed, siren,
        };
        *self.player_vehicle.lock().unwrap_or_else(|e| e.into_inner()) = Some(body);
    }

    /// Removes the player's footprint at the next simulation tick.
    #[func]
    pub fn clear_player_vehicle(&self) {
        *self.player_vehicle.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }
}
