// SPDX-License-Identifier: GPL-3.0-or-later

//! Biome map queries for the renderer, debug views and probes (`VEG-41`).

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

    /// Returns terrain patch `key`'s biome texture for the patch materials and the grass
    /// (`biome_texture`, `biome_world_bounds`): `bytes`, one class id per 8 m texel, row-major
    /// (an R8 image of `width` x `height`, drawn with nearest filtering); `world_bounds`, the
    /// texels' world rectangle `(min_x, min_z, size_x, size_z)`, the patch's land cover's; and
    /// `revision`, the map's. Empty outside the world or before the first snapshot. O(texels),
    /// read from the render snapshot without the core lock.
    #[func]
    pub fn get_biome_patch(&self, key: Vector2i) -> VarDictionary {
        // From the render snapshot, so a patch build never waits for the core.
        let (map, world_size, span) = {
            let snapshot = self.snapshot.read().unwrap();
            (
                snapshot.biome_map.clone(),
                snapshot.terrain_world_size,
                snapshot.terrain_cell_m * snapshot.terrain_patch_interval_cells as f32,
            )
        };
        let mut out = VarDictionary::new();
        let Some(map) = map else {
            return out;
        };
        let Some((bounds, width, height)) = vegetation_api::patch_texel_grid(world_size, span, key)
        else {
            return out;
        };
        let bytes = vegetation_api::biome_texels(&map, bounds, width, height);
        out.set("bytes", PackedByteArray::from(bytes));
        out.set("width", width as i64);
        out.set("height", height as i64);
        out.set("world_bounds", bounds);
        out.set("revision", map.revision() as i64);
        out
    }

    /// Returns the biome classes over `rect` (x world x, y world z) for stamping on the CPU, on
    /// the patch textures' 8 m texels (`VEG-41`): `bytes`, one class id per texel, row-major
    /// (`width` x `height`); `origin`, the first texel's minimum corner, a multiple of `texel_m`
    /// (8 m), so texel `(ix, iz)` holds `floor((p - origin) / texel_m)`; and `revision`, the
    /// map's. Each byte is what `biome_class_at` gives the shader on that texel. Empty for a
    /// rect without area or over 4,096 texels a side. O(texels), read from the render
    /// snapshot without the core lock.
    #[func]
    pub fn get_biome_grid(&self, rect: Rect2) -> VarDictionary {
        let mut out = VarDictionary::new();
        let Some((bounds, width, height)) = vegetation_api::rect_texel_grid(rect) else {
            return out;
        };
        let map = self.biome_map();
        let bytes = vegetation_api::biome_texels(&map, bounds, width, height);
        out.set("bytes", PackedByteArray::from(bytes));
        out.set("origin", Vector2::new(bounds.x, bounds.y));
        out.set("texel_m", bounds.z / width as f32);
        out.set("width", width as i64);
        out.set("height", height as i64);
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
    // The current map from the render snapshot, so no query waits for the core; the core's own
    // before the first snapshot.
    fn biome_map(&self) -> Arc<BiomeMap> {
        let published = self.snapshot.read().unwrap().biome_map.clone();
        published.unwrap_or_else(|| Arc::clone(&self.lock_core().biome_map))
    }
}
