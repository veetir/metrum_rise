// SPDX-License-Identifier: GPL-3.0-or-later

// The biome map under a terrain patch (`VEG-41`): one class id per 8 m texel on the patch's land
// cover texels, uploaded by terrain.gd from SimulationNode.get_biome_patch and copied to the
// grass draws with the other terrain parameters. Ids are Rust's `Biome` (rust/src/simulation/
// biome.rs), appended and never renumbered. Nearest filtering: a class id must not blend.
uniform sampler2D biome_texture : hint_default_black, repeat_disable, filter_nearest;
uniform vec4 biome_world_bounds = vec4(0.0);

const int BIOME_MESIC_FOREST = 0;
const int BIOME_HERB_RICH_FOREST = 1;
const int BIOME_DRY_HEATH_FOREST = 2;
const int BIOME_ROCKY_FOREST = 3;
const int BIOME_SPRUCE_MIRE = 4;
const int BIOME_PINE_MIRE = 5;
const int BIOME_OPEN_MIRE = 6;
const int BIOME_LAKESHORE = 7;
const int BIOME_MEADOW = 8;
const int BIOME_ESKER = 9;
const int BIOME_CLEARCUT = 10;
const int BIOME_WATER = 11;

// The class id at a world point, or -1 where the draw has no biome texture yet.
int biome_class_at(vec2 world_xz) {
	if (biome_world_bounds.z <= 0.0 || biome_world_bounds.w <= 0.0) {
		return -1;
	}
	vec2 uv = (world_xz - biome_world_bounds.xy) / biome_world_bounds.zw;
	return int(texture(biome_texture, uv).r * 255.0 + 0.5);
}
