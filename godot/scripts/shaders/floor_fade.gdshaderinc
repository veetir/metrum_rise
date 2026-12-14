// The forest floor's ring edge (understory_floor.gd FLOOR_FADE_M). The floor is stamped over square
// chunks out to a ring around the camera, so its outer edge would be the chunks' straight sides.
// Instead a floor plant is drawn while a hash of its position lies under the share a band leaves at
// its distance from the main camera: inside the band every plant, beyond it none, and between a
// thinning that frays the edge plant by plant. Whole plants, decided per instance in vertex(), so
// it costs no fragment discard. The shadow passes keep the main camera's distance.

// Materials outside the floor keep the default band, which drops nothing.
uniform vec2 floor_fade_m = vec2(1.0e9, 2.0e9);
// The band over which a reduced model takes over from its full one (understory_floor.gd
// _switch_m): the full model's floor_fade_m is this band, and its reduced model's floor_fade_in_m.
// A plant kept by one is dropped by the other, as both read the same hash of the same origin.
// The default keeps every plant.
uniform vec2 floor_fade_in_m = vec2(-2.0, -1.0);

// With a cell size, the fade out decides by the PATCH_M cell the plant stands in (its centre's
// hash and distance) rather than by the plant: understory_floor.gd sets it where its patches take
// over, and a patch, whose origin is its cell's centre, fades in by the same hash and distance, so
// each cell draws its plants or its patch and never neither. 0: by the plant.
uniform float floor_fade_out_cell_m = 0.0;

// An integer hash of a centimetre position, 0 to 1: float sine hashes lose their bits at world
// coordinates of kilometres.
float floor_fade_hash(vec2 xz) {
	uvec2 p = uvec2(ivec2(floor(xz * 100.0)));
	uint h = p.x * 1664525u ^ (p.y * 1013904223u + 0x9e3779b9u);
	h ^= h >> 16u;
	h *= 0x7feb352du;
	h ^= h >> 15u;
	return float(h & 0xffffu) / 65536.0;
}

// Whether the floor plant at `origin` is drawn from `main_camera`. Call from vertex(), where
// MODEL_MATRIX includes the MultiMesh instance's transform.
bool floor_fade_keeps(vec3 origin, vec3 main_camera) {
	vec3 out_at = origin;
	if (floor_fade_out_cell_m > 0.0) {
		out_at.xz = (floor(origin.xz / floor_fade_out_cell_m) + 0.5) * floor_fade_out_cell_m;
	}
	float share = 1.0 - smoothstep(floor_fade_m.x, floor_fade_m.y, distance(out_at, main_camera));
	float taken = 1.0 - smoothstep(floor_fade_in_m.x, floor_fade_in_m.y, distance(origin, main_camera));
	return floor_fade_hash(out_at.xz) < share && floor_fade_hash(origin.xz) >= taken;
}
