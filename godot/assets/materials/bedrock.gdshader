// SPDX-License-Identifier: GPL-3.0-or-later

shader_type spatial;

uniform float specular = 0.22;
uniform vec3 stone = vec3(0.178, 0.186, 0.202);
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
	NORMAL = normalize(mix(NORMAL, face, 0.26));
	vec2 p = rock_world.xz;
	vec2 g = vec2(dot(p, vec2(0.868, 0.497)), dot(p, vec2(-0.497, 0.868)));
	float footprint = max(0.015, length(fwidth(p)));
	float weathering = grain(g * vec2(0.072, 0.19));
	float broad = grain(g * vec2(0.21, 0.63));
	float streak = grain(g * vec2(0.42, 3.3) + 1.4 * broad);
	float flakes = mix(grain(p * 2.6), 0.5, smoothstep(0.23, 0.90, footprint));
	float grit = mix(grain(p * 13.0), 0.5, smoothstep(0.045, 0.19, footprint));
	float lichen = smoothstep(0.56, 0.69, 0.32 * broad + 0.36 * flakes + 0.32 * grit);
	float seams = 1.0 - smoothstep(0.07, 0.54, UV.x + (flakes - 0.5) * 0.46 + (weathering - 0.5) * 0.44);
	float dry = smoothstep(0.27, 0.41, UV.y + 0.08 * (flakes - 0.5));
	float washed = 1.0 - smoothstep(0.51, 0.81, UV.y + 0.17 * (broad - 0.5));
	vec3 base = stone * (0.36 + 0.54 * broad + 0.37 * flakes + 0.38 * streak + 0.65 * (grit - 0.5));
	base = mix(base, vec3(0.32, 0.33, 0.27), lichen * 0.79);
	// Fine dark mineral seams crossing the much wider, modelled joints.
	vec2 fault = vec2(g.x + 0.37 * g.y, g.y - 0.08 * g.x)
		+ vec2(2.2, -1.6) * weathering + 0.49 * broad + 0.11 * flakes;
	vec2 spacing = vec2(8.7, 5.2);
	vec2 band = floor(fault / spacing);
	vec2 offset = vec2(grain_hash(vec2(band.x, 3.0)), grain_hash(vec2(7.0, band.y)));
	vec2 line = abs(fract(fault / spacing) - (0.19 + 0.62 * offset)) * spacing;
	vec2 cracks = 1.0 - smoothstep(vec2(0.009), vec2(0.029 + footprint), line);
	// Let one set die away where the other is strong, avoiding a continuous grid.
	float broken = smoothstep(0.32, 0.68, weathering + 0.33 * (broad - 0.5));
	base *= 1.0 - 0.76 * mix(cracks.x, cracks.y, broken)
		* smoothstep(0.29, 0.61, streak) * min(1.0, 0.067 / footprint);
	float dark = 1.0 - smoothstep(0.24, 0.49, weathering * 0.65 + 0.21 * flakes + 0.14 * broad);
	base *= 1.0 - 0.44 * dark;
	base = mix(base, vec3(0.069, 0.076, 0.037), seams * 0.86);
	base = mix(base, stone * 1.49, washed * 0.75);
	ALBEDO = base * mix(0.18, 1.0, dry);
	ROUGHNESS = mix(0.39, 0.91, dry);
	SPECULAR = specular;
}
