// SPDX-License-Identifier: GPL-3.0-or-later

//! Biome map queries for debug views and probes (`VEG-41`).

use super::*;
use crate::simulation::biome::BiomeMap;
use std::sync::Arc;

#[godot_api(secondary)]
impl SimulationNode {
    /// Returns the biome at a world point: `primary` and `secondary` (class ids), their names
    /// `primary_name` and `secondary_name`, and `blend`, the secondary's share (0 to 0.5).
    #[func]
    pub fn get_biome_at(&self, world_x: f32, world_z: f32) -> VarDictionary {
        let map = self.biome_map();
        let sample = map.biome_at(world_x, world_z);
        let mut out = VarDictionary::new();
        out.set("primary", sample.primary as i64);
        out.set("secondary", sample.secondary as i64);
        out.set("primary_name", sample.primary.name());
        out.set("secondary_name", sample.secondary.name());
        out.set("blend", sample.blend);
        out
    }

    /// Returns the whole biome map for the terrain debug view: `data`, one class id byte per
    /// terrain sample, row-major (an R8 image of `width` x `height`); `bounds`, the image's world
    /// rectangle `(min_x, min_z, size_x, size_z)` with each texel centred on its sample; and
    /// `revision`. O(samples), built off the core lock.
    #[func]
    pub fn get_biome_debug_map(&self) -> VarDictionary {
        let map = self.biome_map();
        let (width, height) = map.grid_dimensions();
        let (origin_x, origin_z) = map.origin();
        let cell = map.cell_m();
        let mut out = VarDictionary::new();
        out.set("data", PackedByteArray::from(map.clone_dense()));
        out.set("width", width as i64);
        out.set("height", height as i64);
        out.set(
            "bounds",
            Vector4::new(
                origin_x - cell * 0.5,
                origin_z - cell * 0.5,
                width as f32 * cell,
                height as f32 * cell,
            ),
        );
        out.set("revision", map.revision() as i64);
        out
    }

    /// Returns the biome map's revision, which changes whenever the map is replaced.
    #[func]
    pub fn get_biome_map_revision(&self) -> i64 {
        self.biome_map().revision() as i64
    }
}

impl SimulationNode {
    // The current map, held past the core lock.
    fn biome_map(&self) -> Arc<BiomeMap> {
        Arc::clone(&self.lock_core().biome_map)
    }
}
