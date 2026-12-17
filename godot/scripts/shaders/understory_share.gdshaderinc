// SPDX-License-Identifier: GPL-3.0-or-later

// Where the forest floor replaces grass (VEG-45): the biome class's floor set and the stand's
// crown cover, shared by the terrain, which draws the floor's far colour there, and the grass,
// which grows no blade there. Needs biome_class.gdshaderinc and the land_cover_texture and
// land_cover_world_bounds uniforms.

// The floor set a biome class grows, as an index into understory_floor.gd SET_NAMES, or -1 where
// the class is grass and grows no floor: the ground looks (VEG-45), matching BIOME_SETS there.
int understory_set(int id) {
	if (id == 0 || id == 1 || id == 4 || id == 5 || id == 10) return 0; // forest floor: mesic
	if (id == 2 || id == 9) return 1; // rock heath: dry_heath
	if (id == 3) return 2; // rock heath with bedrock: rocky
	// Shore: lakeshore, and the dry rim of a water texel (an 8 m texel is water where its sample
	// is, so the bank above the drawn waterline inside it is land; the bed colour covers the rest).
	if (id == 7 || id == 11) return 6;
	return -1;
}
// The rock heath and shore sets grow their floor without the stand ramp (OPEN_CANOPY_SETS in
// understory_floor.gd).
bool understory_open_canopy(int id) {
	int floor_set = understory_set(id);
	return floor_set == 1 || floor_set == 2 || floor_set == 4 || floor_set == 6;
}
// The class at a point with the floor's border jitter (understory_floor.gd _set_at,
// BORDER_JITTER_M), so the terrain's class edges wander with the floor's instead of following
// the 8 m texels in straight steps.
int understory_class_at(vec2 world_xz) {
	vec2 jitter = vec2(sin(world_xz.x * 0.31 + sin(world_xz.y * 0.23) * 2.0),
		cos(world_xz.y * 0.29 + sin(world_xz.x * 0.19) * 2.0));
	return biome_class_at(world_xz + jitter * 3.5);
}
// The share of open-canopy classes over the stand's 3 x 3 taps. Taking the class at the pixel
// alone switched the ramp off at each 8 m class texel's edge, and a rocky block in a sparse mesic
// stand drew as a hard-edged square of floor colour.
float understory_open_share(vec2 world_xz) {
	float open = 0.0;
	for (int j = -1; j <= 1; j++) {
		for (int i = -1; i <= 1; i++) {
			open += understory_open_canopy(understory_class_at(world_xz + vec2(float(i), float(j)) * 12.0))
				? 1.0 : 0.0;
		}
	}
	return open / 9.0;
}
// The floor's stand ramp over the crown cover's ~40 m mean (STAND_RAMP in understory_floor.gd).
const vec2 UNDERSTORY_STAND_RAMP = vec2(0.015, 0.07);
// Crown cover averaged over about 40 m, as the floor's stand grid averages the 5 x 5 texels around
// its own (get_vegetation_stand_cover) and understory_floor.gd _stand_ramp reads it bilinear. Its
// threshold jitter is left out: on the far ground's smooth blend it drew streaks across a
// clearing's edge, where the near floor frays it into scattered plants. A 3 x 3 grid of bilinear taps 12 m (1.5 texels) apart,
// weighted 2:1:2 on each axis, puts a fifth of the weight on each of those texels as the box does
// (exact at a texel centre). Equal weights put a third on the middle one: over a gap between crowns
// the mean dipped below the floor's, the far ground opened meadow where the near floor still grew,
// and a clearing drew 1.6-2.0x the near one at every hour (RENDER-88). A sparse plus of taps two
// texels out dipped wherever one tap fell in a gap, and the ground there lost the floor's colour.
float understory_stand(vec2 world_xz, float here, vec2 uv) {
	// Empty bounds: the patch's cover is still being built (terrain.gd _empty_land_cover_stage).
	// Read as no crowns, a forest that a fast zoom reached first drew a meadow with grass on it
	// until its cover landed; the floor's classes are forest, so they draw closed meanwhile.
	if (land_cover_world_bounds.z <= 0.0) {
		return 1.0;
	}
	vec2 step_uv = vec2(12.0) / max(land_cover_world_bounds.zw, vec2(0.001));
	float sum = here;
	for (int j = -1; j <= 1; j++) {
		for (int i = -1; i <= 1; i++) {
			if (i != 0 || j != 0) {
				sum += texture(land_cover_texture, uv + vec2(float(i), float(j)) * step_uv).r
					* float((i == 0 ? 1 : 2) * (j == 0 ? 1 : 2));
			}
		}
	}
	return sum / 25.0;
}
// The share of the ground at a point that is forest floor, not grass: 1 in a closed stand of a
// floor class, ramping to 0 over the stand ramp; open-canopy classes take it without crowns.
// here is the crown cover at uv, the land cover texture's coordinate of the point.
float understory_share_at(vec2 world_xz, float here, vec2 uv) {
	if (understory_set(understory_class_at(world_xz)) < 0) {
		return 0.0;
	}
	return smoothstep(UNDERSTORY_STAND_RAMP.x, UNDERSTORY_STAND_RAMP.y,
		mix(understory_stand(world_xz, here, uv), 1.0, understory_open_share(world_xz)));
}
