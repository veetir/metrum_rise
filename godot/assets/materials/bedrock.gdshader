// SPDX-License-Identifier: GPL-3.0-or-later

shader_type spatial;

uniform float specular = 0.22;
uniform vec3 stone = vec3(0.218, 0.221, 0.228);
#include "res://scripts/shaders/standard_light.gdshaderinc"

varying vec3 rock_world;

void vertex() {
	rock_world = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
	float retreat = smoothstep(230.0, 430.0, distance(CAMERA_POSITION_WORLD, rock_world));
	VERTEX.y -= retreat * (max(UV.x, 0.0) + 0.6);
}

float grain_hash(vec2 p) {
	vec3 q = fract(p.xyx * vec3(0.1031, 0.1030, 0.0973));
	q += dot(q, q.yzx + 33.33);
	return fract((q.x + q.y) * q.z);
}

float grain(vec2 p) {
	vec2 i = floor(p);
	vec2 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	return mix(mix(grain_hash(i), grain_hash(i + vec2(1, 0)), f.x),
		mix(grain_hash(i + vec2(0, 1)), grain_hash(i + 1.0), f.x), f.y);
}

void fragment() {
	standard_light_cloud_sun = standard_light_cloud(VERTEX, INV_VIEW_MATRIX);
	vec3 face = normalize(cross(dFdy(VERTEX), dFdx(VERTEX)));
	NORMAL = face;
	vec2 p = rock_world.xz;
	vec2 g = vec2(dot(p, vec2(0.868, 0.497)), dot(p, vec2(-0.497, 0.868)));
	float broad = grain(g * vec2(0.20, 0.62));
	float flakes = grain(p * 2.6);
	float grit = mix(grain(p * 13.0), 0.5, smoothstep(0.045, 0.19, length(fwidth(p))));
	float lichen = smoothstep(0.58, 0.73, 0.51 * broad + 0.29 * flakes + 0.20 * grit);
	float seams = 1.0 - smoothstep(0.05, 0.38, UV.x + (flakes - 0.5) * 0.29);
	float dry = smoothstep(0.17, 0.31, UV.y + 0.08 * (flakes - 0.5));
	float washed = 1.0 - smoothstep(0.38, 0.65, UV.y + 0.17 * (broad - 0.5));
	vec3 base = stone * (0.66 + 0.53 * broad + 0.21 * flakes + 0.38 * (grit - 0.5));
	base = mix(base, vec3(0.30, 0.32, 0.26), lichen * 0.74);
	base = mix(base, vec3(0.069, 0.076, 0.037), seams * 0.86);
	base = mix(base, stone * 1.38, washed * 0.66);
	ALBEDO = base * mix(0.29, 1.0, dry);
	ROUGHNESS = mix(0.39, 0.91, dry);
	SPECULAR = specular;
}
