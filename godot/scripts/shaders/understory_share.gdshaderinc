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
// The rock heath and shore sets grow their floor without the stand ramp: the open-canopy share
// that says where is built in Rust with the land cover (OPEN_CANOPY_CLASSES in land_cover.rs).
// The class at a point with the floor's border jitter (understory_floor.gd _set_at,
// BORDER_JITTER_M), so the terrain's class edges wander with the floor's instead of following
// the 8 m texels in straight steps.
int understory_class_at(vec2 world_xz) {
	vec2 jitter = vec2(sin(world_xz.x * 0.31 + sin(world_xz.y * 0.23) * 2.0),
		cos(world_xz.y * 0.29 + sin(world_xz.x * 0.19) * 2.0));
	return biome_class_at(world_xz + jitter * 3.5);
}
// The floor's stand and open-ground inputs come with the crown cover in the patch's land cover
// texture (Rust `Coverage::floor_bytes`, VEG-52): G the crown cover averaged over the 5 x 5 texels
// (40 m) around each 8 m texel, stored as its square root; B the share of open-canopy classes
// among nine taps 12 m apart through the border jitter. The shaders took 9 taps of each per pixel,
// the grass again per blade; one bilinear fetch now gives both, the same numbers for the terrain
// and the grass. The stand ramp below is the floor's (STAND_RAMP in understory_floor.gd).
const vec2 UNDERSTORY_STAND_RAMP = vec2(0.015, 0.07);
// The callers fetch the land cover texel once (`texture(land_cover_texture, uv)`) and read its
// channels through these.
// The share of open-canopy classes around a point: taking the class at the pixel alone switched
// the ramp off at each 8 m class texel's edge, and a rocky block in a sparse mesic stand drew as a
// hard-edged square of floor colour.
float understory_open_share(vec4 land_cover) {
	return land_cover.b;
}
// The stand's crown cover over about 40 m, 0 to 1. Empty bounds: the patch's cover is still being
// built (terrain.gd _empty_land_cover_stage). Read as no crowns, a forest that a fast zoom reached
// first drew a meadow with grass on it until its cover landed; the floor's classes are forest, so
// they draw closed meanwhile.
float understory_stand(vec4 land_cover) {
	if (land_cover_world_bounds.z <= 0.0) {
		return 1.0;
	}
	return land_cover.g * land_cover.g;
}
// The forest floor's share of the ground from the stand's crowns and the open-canopy share: the
// stand ramp over the crowns (wandering by up to 0.025 so the edge is no contour of the 8 m
// field), then mixed toward 1 by the open share, so an open-canopy class edge blends over the
// share's 24 m. Mixed first and ramped after, one open tap in nine (0.11) passed the 0.07 ramp
// top and the blend was a hard edge. The 3D floor's cover lattice takes the same
// (understory_floor.gd _floor_share), so its plants, the terrain's floor colour and the grass's
// gap end at one edge (VEG-52).
float understory_ground_share(vec2 world_xz, float crowns, float open_share) {
	float wander = sin(world_xz.x * 0.73 + sin(world_xz.y * 0.41) * 2.0)
		* cos(world_xz.y * 0.67 + sin(world_xz.x * 0.37) * 2.0);
	return mix(smoothstep(UNDERSTORY_STAND_RAMP.x, UNDERSTORY_STAND_RAMP.y, crowns - 0.025 * wander),
		1.0, open_share);
}
// The share of the ground at a point that is forest floor, not grass, gated by the class there.
// uv is the land cover texture's coordinate of the point.
float understory_share_at(vec2 world_xz, vec2 uv) {
	if (understory_set(understory_class_at(world_xz)) < 0) {
		return 0.0;
	}
	vec4 land_cover = texture(land_cover_texture, uv);
	return understory_ground_share(world_xz, understory_stand(land_cover),
		understory_open_share(land_cover));
}
