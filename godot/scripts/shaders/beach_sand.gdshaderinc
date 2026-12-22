// SPDX-License-Identifier: GPL-3.0-or-later

// The sand of a painted beach (VEG-58): dry, damp and soaked bands by the height over the water
// beside it, sand under the shallows, dents that take the sun, and tone at several scales. All of
// it comes from world-space noise on lattices turned against each other, so nothing repeats.
// Needs ground_grass.gdshaderinc (noise2d, hash12, hash22) and water_contour.gdshaderinc.

struct BeachSand {
	vec3 albedo;
	// The slope of the dents, down the world x and z axes, for the caller's normal.
	vec2 tilt;
	float roughness;
	float specular;
	// How far the surface is a wet film that mirrors the sky.
	float film;
};

// Dry sand after Valkeinen beach in Kuopio: a muted, slightly pink grey-beige. The ground's sun
// term multiplies by the albedo twice (terrain_surface light()), so these lie above the measured
// reflectance.
const vec3 BEACH_DRY = vec3(0.520, 0.464, 0.418);
const vec3 BEACH_DRY_WARM = vec3(0.530, 0.460, 0.400);
// Wet sand is darker and a little warmer, by the photographs' wet to dry ratio of 0.5 to 0.8.
const vec3 BEACH_DAMP = vec3(0.74, 0.72, 0.69);
const vec3 BEACH_SOAKED = vec3(0.57, 0.55, 0.51);
// The bed darkens with depth and fades out to the lake's own bed.
const vec2 BEACH_BED_FADE_M = vec2(0.60, 3.20);
const vec2 BEACH_DENT_FADE_M = vec2(40.0, 80.0);
// The share of light the dents take from the sand once they are too small to draw.
const float BEACH_DENT_MEAN = 0.96;

// x: the water's depth over the ground, negative on dry ground, as terrain_bed_depth has it.
// y: how surely the water's level is known, 1 beside wet samples and fading to 0 over the last
// dry cell, so a band above the waterline ends in no lattice edge.
vec2 beach_waterline(vec2 water_uv, float ground_y) {
	vec2 size = max(watermap_texture_size, vec2(1.0));
	vec2 at = water_uv * size - 0.5;
	vec2 f = fract(at);
	ivec2 first = ivec2(floor(at));
	ivec2 to_height = ivec2(round(inner_sample_offset_texels - watermap_inner_sample_offset_texels));
	ivec2 water_last = ivec2(size) - ivec2(1);
	ivec2 height_last = textureSize(heightmap, 0) - ivec2(1);
	float level = 0.0;
	float wet = 0.0;
	float near = 0.0;
	for (int corner = 0; corner < 4; corner++) {
		ivec2 step_to = ivec2(corner % 2, corner / 2);
		ivec2 texel = clamp(first + step_to, ivec2(0), water_last);
		float depth = texelFetch(watermap, texel, 0).r;
		if (depth > 0.001) {
			level += texelFetch(heightmap, clamp(texel + to_height, ivec2(0), height_last), 0).r + depth;
			wet += 1.0;
			vec2 share = mix(1.0 - f, f, vec2(step_to));
			near += share.x * share.y;
		}
	}
	if (wet <= 0.0) {
		return vec2(-1000.0, 0.0);
	}
	return vec2(min(level / wet - ground_y, textureLod(watermap, water_uv, 0.0).r), near);
}

// The painted share sharpened to an uneven edge, where grass and sand reach into each other.
// Under the water (`wet` 1) it thins out over metres instead, so no beach ends in a line there.
float beach_edge(float share, vec2 xz, float wet) {
	float ragged = 0.55 * noise2d(xz * 0.47 + vec2(5.0, 13.0))
		+ 0.17 * noise2d(xz * 6.7)
		+ 0.28 * noise2d(mat2(vec2(0.6, 0.8), vec2(-0.8, 0.6)) * xz * 2.1);
	return smoothstep(mix(0.44, 0.12, wet), mix(0.54, 0.92, wet), share + (ragged - 0.5) * 0.46);
}

// Value noise with its slope: xy the derivative over p, z the value less a half.
vec3 beach_noise_slope(vec2 p) {
	vec2 i = floor(p);
	vec2 f = fract(p);
	float a = hash12(i);
	float b = hash12(i + vec2(1.0, 0.0));
	float c = hash12(i + vec2(0.0, 1.0));
	float d = hash12(i + vec2(1.0, 1.0));
	vec2 u = f * f * (3.0 - 2.0 * f);
	vec2 du = 6.0 * f * (1.0 - f);
	float cross_term = a - b - c + d;
	return vec3(du * (vec2(b - a, c - a) + cross_term * u.yx),
		a + (b - a) * u.x + (c - a) * u.y + cross_term * u.x * u.y - 0.5);
}

// Trodden sand: rounded hollows run together, with soft uneven ridges between them. The slope in
// xy and the height in z, metres, both from a lattice of `cell_m` and ridges `height_m` high.
vec3 beach_ridges(vec2 xz, float cell_m, float height_m) {
	vec3 n = beach_noise_slope(xz / cell_m) * 2.0;
	float ridge = sqrt(n.z * n.z + 0.05);
	return vec3(-height_m * n.z / ridge * n.xy / cell_m, height_m * (0.45 - ridge));
}

// `line` is beach_waterline's; `pixel_m` the ground a pixel covers, taken by the caller outside
// any branch. Nine noise reads near the camera, four past the grains and dents.
BeachSand beach_sand(vec2 xz, vec2 line, float distance_m, float pixel_m) {
	BeachSand sand;
	const mat2 TURN_A = mat2(vec2(0.80, 0.60), vec2(-0.60, 0.80));
	const mat2 TURN_B = mat2(vec2(0.28, 0.96), vec2(-0.96, 0.28));
	float broad = noise2d(TURN_B * xz * 0.043 + vec2(11.0, 3.0));
	float mid = noise2d(TURN_A * xz * 0.24 + vec2(7.0, 31.0));
	float fine = noise2d(TURN_B * xz * 1.7);
	float patches = noise2d(TURN_A * xz * 0.105 + vec2(19.0, 47.0));
	vec3 color = mix(BEACH_DRY, BEACH_DRY_WARM, 0.5 * broad + 0.5 * mid);
	color *= 1.0 + 0.15 * (broad - 0.5) + 0.17 * (mid - 0.5) + 0.11 * (fine - 0.5);

	// Moisture stands in broad patches, and what dried longest is bleached.
	float moist = smoothstep(0.44, 0.66, 0.6 * patches + 0.3 * mid + 0.1 * fine);
	float bleached = smoothstep(0.46, 0.70, 0.6 * (1.0 - patches) + 0.4 * broad);
	color *= mix(vec3(1.0), vec3(0.78, 0.77, 0.75), moist) * (1.0 + 0.07 * bleached);

	// The bands' edges wander as the last waves left them.
	float above = -line.x + 0.30 * (mid - 0.5) + 0.10 * (fine - 0.5);
	float known = smoothstep(0.0, 0.18, line.y);
	float damp = known * (1.0 - smoothstep(0.30, 0.90, above));
	float soaked = known * (1.0 - smoothstep(0.08, 0.38, above));
	// Two faint broken lines where higher water stood.
	vec2 stood = (vec2(above) - vec2(0.50, 0.86)) / vec2(0.022, 0.030);
	vec2 lines = exp(-stood * stood) * smoothstep(vec2(0.35), vec2(0.62), vec2(fine, mid));
	color *= 1.0 - 0.16 * known * max(lines.x, lines.y) * (1.0 - smoothstep(0.05, 0.25, pixel_m));

	// Grains, each scale gone before it is finer than a pixel.
	float coarse_grain = 1.0 - smoothstep(0.25, 0.9, pixel_m * 19.0);
	if (coarse_grain > 0.0) {
		float fine_grain = 1.0 - smoothstep(0.25, 0.9, pixel_m * 47.0);
		float grain = coarse_grain * (noise2d(TURN_A * xz * 19.0) - 0.5);
		if (fine_grain > 0.0) {
			grain += fine_grain * (noise2d(TURN_B * xz * 47.0) - 0.5);
		}
		color *= 1.0 + 0.15 * grain * (1.0 - 0.5 * soaked);
	}

	// Feet, wind and rain leave dry sand uneven, more in some parts than others; the waves
	// smooth the wet strip.
	sand.tilt = vec2(0.0);
	float worn = (1.0 - damp) * (1.0 - 0.35 * moist) * mix(0.35, 1.0, smoothstep(0.30, 0.66, mix(mid, broad, 0.35)));
	float dents_near = 1.0 - smoothstep(BEACH_DENT_FADE_M.x, BEACH_DENT_FADE_M.y, distance_m);
	color *= mix(1.0, BEACH_DENT_MEAN, worn * (1.0 - dents_near));
	if (worn * dents_near > 0.0) {
		// Bent by the broader tones, so the ridges keep no lattice direction.
		vec2 bent = xz + 0.8 * vec2(mid, broad) + 0.10 * fine;
		vec3 steps = beach_ridges(TURN_A * bent, 0.52, 0.030);
		vec3 scuffs = beach_ridges(TURN_B * bent, 0.21, 0.009);
		vec3 swells = beach_noise_slope(TURN_B * xz / 1.9) * vec3(vec2(0.10 / 1.9), 0.10);
		float strength = worn * dents_near;
		// Slopes turned back from each lattice to the world.
		sand.tilt = -(steps.xy * TURN_A + (scuffs.xy + swells.xy) * TURN_B) * strength;
		// A hollow sees less sky than a rim.
		color *= clamp(1.0 + (5.0 * (steps.z + scuffs.z) + 0.8 * swells.z) * strength, 0.80, 1.08);
	}

	color *= mix(vec3(1.0), BEACH_DAMP, damp);
	color *= mix(vec3(1.0), BEACH_SOAKED / BEACH_DAMP, soaked);
	// Silt gathers in patches on the bed, more of it deeper.
	float bed = smoothstep(BEACH_BED_FADE_M.x, BEACH_BED_FADE_M.y, line.x + 0.5 * (mid - 0.5) * smoothstep(0.1, 0.5, line.x));
	sand.albedo = mix(color, LAKE_BED_COLOR, bed);
	sand.film = 0.18 * soaked * step(line.x, 0.0);
	sand.roughness = mix(mix(0.97, 0.86, damp), 0.38, soaked);
	sand.specular = mix(0.08, 0.35, soaked);
	return sand;
}
