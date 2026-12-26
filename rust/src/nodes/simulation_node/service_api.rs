// SPDX-License-Identifier: GPL-3.0-or-later

//! The service vehicles (`docs/traffic.md` "Service vehicles") as drive mode and the street
//! sweeping see them; the rules are in [`crate::nodes::sim::core::service_fleet`].

use super::*;

#[godot_api(secondary)]
impl SimulationNode {
    /// The city's service vehicles, eight floats each: id, duty (0 sweeps, 1 collects garbage),
    /// x, y, z, the turn (0 has the nose along -Z), speed and flags (1 on a street, 2 at bins).
    /// `false` while the simulation holds the core. `O(service vehicles)`.
    #[func]
    pub fn get_service_vehicles(&self) -> Variant {
        let Some(core) = self.try_lock_core() else {
            return false.to_variant();
        };
        let mut rows = Vec::new();
        for v in core.seen_services() {
            let y = if v.on_lane {
                v.at.y
            } else {
                core.get_world_surface_height_internal(Vector2::new(v.at.x, v.at.z))
            };
            let flags = u8::from(v.on_lane) | u8::from(v.works) << 1;
            rows.extend([
                v.id as f32,
                f32::from(v.duty as u8),
                v.at.x,
                y,
                v.at.z,
                (-v.dir.x).atan2(-v.dir.y),
                v.speed,
                f32::from(flags),
            ]);
        }
        PackedFloat32Array::from(rows).to_variant()
    }

    /// Keeps a garbage truck at the bins it stopped for a second longer: its helper is out.
    #[func]
    pub fn hold_service_vehicle(&self, id: i64) {
        if let (Some(mut core), Ok(id)) = (self.try_lock_core(), u32::try_from(id)) {
            core.hold_service(id);
        }
    }

    /// Whether the player collects the garbage: the city's trucks leave the bins alone then.
    /// `false` when it could not be told now.
    #[func]
    pub fn set_player_collects_garbage(&self, collects: bool) -> bool {
        let Some(mut core) = self.try_lock_core() else {
            return false;
        };
        core.services.player_collects = collects;
        true
    }
}
