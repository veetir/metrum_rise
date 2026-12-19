// SPDX-License-Identifier: GPL-3.0-or-later

shader_type spatial;
#ifdef WATER_REFLECTION_PROXY
render_mode cull_disabled;
#include "res://scripts/shaders/water_reflection.gdshaderinc"
#endif

uniform float specular = 0.22;
uniform vec3 stone = vec3(0.178, 0.186, 0.202);
#include "res://scripts/shaders/standard_light.gdshaderinc"

varying vec3 rock_world;

void vertex() {
	rock_world = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

// Hash integer cells before conversion to float. At map scale small mineral
// cells lose most of their low bits in a floating-point hash.
float grain_hash(vec2 p) {
	uvec2 cell = uvec2(ivec2(p));
	uint h = cell.x * 0x27d4eb2du ^ cell.y * 0x165667b1u;
	h ^= h >> 15u;
	h *= 0x2c1b3c6du;
	h ^= h >> 12u;
	return float(h & 65535u) / 65535.0;
}

float grain(vec2 p) {
	vec2 i = floor(p);
	vec2 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	return mix(mix(grain_hash(i), grain_hash(i + vec2(1, 0)), f.x),
		mix(grain_hash(i + vec2(0, 1)), grain_hash(i + 1.0), f.x), f.y);
}

void fragment() {
#ifdef WATER_REFLECTION_PROXY
	// Same signed coverage as the terrain at the active mirror plane.
	float clip_distance = rock_world.y - water_reflection_mirror_plane(CAMERA_VISIBLE_LAYERS);
	if (clip_distance <= -0.5 * max(fwidth(clip_distance), 0.0001)) {
		discard;
	}
	ALPHA = 0.5 + clip_distance;
	ALPHA_ANTIALIASING_EDGE = 0.5;
	ALPHA_TEXTURE_COORDINATE = FRAGCOORD.xy;
#endif
	standard_light_cloud_sun = standard_light_cloud(VERTEX, INV_VIEW_MATRIX);
	vec3 face = normalize(cross(dFdy(VERTEX), dFdx(VERTEX)));
	NORMAL = normalize(mix(NORMAL, face, 0.26));
	vec2 p = rock_world.xz;
	vec2 g = vec2(dot(p, vec2(0.868, 0.497)), dot(p, vec2(-0.497, 0.868)));
	float footprint = max(length(dFdx(p)), length(dFdy(p)));
	float weathering = grain(g * vec2(0.072, 0.19));
	float broad = grain(g * vec2(0.21, 0.63));
	float streak = mix(grain(g * vec2(0.42, 3.3) + 1.4 * broad), 0.5,
		smoothstep(0.10, 0.39, footprint));
	float flakes = mix(grain(p * 2.6), 0.5, smoothstep(0.15, 0.51, footprint));
	// Rotated bands of feldspar and mica. Average each octave to neutral
	// independently as the pixel comes to span a mineral cell.
	vec2 q = vec2(dot(p, vec2(0.6, 0.8)), dot(p, vec2(-0.8, 0.6)));
	float grit = mix(grain(q * 15.0), 0.5, smoothstep(0.03, 0.084, footprint));
	float crystals = 0.0;
	float spots = 0.0;
	if (footprint < 0.04) {
		float chips = grain(p * 47.0 + grit * 0.58);
		float dust = grain(q * 127.0 + chips * 0.42);
		float fines = grain(p * 289.0 + dust * 0.31);
		float chip_weight = 1.0 - smoothstep(0.009, 0.04, footprint);
		float dust_weight = 1.0 - smoothstep(0.003, 0.015, footprint);
		float fine_weight = 1.0 - smoothstep(0.0015, 0.006, footprint);
		crystals = (chips - 0.5) * chip_weight * 0.56
			+ (dust - 0.5) * dust_weight * 1.40 + (fines - 0.5) * fine_weight * 1.45;
		spots = smoothstep(0.65, 0.76, 0.52 * grit + 0.33 * chips + 0.15 * mix(0.5, dust, dust_weight)) * chip_weight;
	}
	float lichen = smoothstep(0.52, 0.74, 0.32 * broad + 0.36 * flakes + 0.32 * grit + 0.06 * crystals);
	float seams = 1.0 - smoothstep(0.07, 0.54, UV.x + (flakes - 0.5) * 0.46 + (weathering - 0.5) * 0.44);
	float dry = smoothstep(0.27, 0.41, UV.y + 0.08 * (flakes - 0.5));
	float washed = 1.0 - smoothstep(0.51, 0.81, UV.y + 0.17 * (broad - 0.5));
	vec3 base = stone * (0.54 + 0.43 * broad + 0.29 * flakes + 0.21 * streak + 0.37 * (grit - 0.5));
	base = mix(base, vec3(0.30, 0.32, 0.25), lichen * 0.76);
	float dark = 1.0 - smoothstep(0.24, 0.49, weathering * 0.65 + 0.21 * flakes + 0.14 * broad);
	base *= 1.0 - 0.44 * dark;
	base = mix(base, vec3(0.069, 0.076, 0.037), seams * 0.86);
	base = mix(base, stone * 1.49, washed * 0.75);
	base = mix(base, vec3(0.39, 0.41, 0.29), spots * 0.81);
	ALBEDO = base * clamp(1.0 + crystals, 0.24, 2.1) * mix(0.18, 1.0, dry);
	ROUGHNESS = mix(0.39, 0.91, dry);
	SPECULAR = specular;
}
