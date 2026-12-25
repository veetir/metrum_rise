// SPDX-License-Identifier: GPL-3.0-or-later

// A path split between walking and cycling (`ROAD-150`, docs/roads.md): darker asphalt on the
// cycling half, a white line beside it and a painted bicycle now and then in each direction.
// path_m = (metres along, metres into the cycling half from the line), riders keeping right, so
// those going along +x ride at the larger y. Rust writes it (`Uvs::Split`, top_surface.rs).
// Fixed work a fragment, no textures; a painted bicycle is only worked out inside its own box.
#ifndef CYCLE_PATH_INCLUDED
#define CYCLE_PATH_INCLUDED

const float CYCLE_LINE_HALF_M = 0.05;
const float CYCLE_SYMBOL_SPACING_M = 24.0;
// The symbol's half length along the path, stretched as road paint is, and half width across.
const vec2 CYCLE_SYMBOL_HALF_M = vec2(0.70, 0.46);
const vec3 CYCLE_PAINT = vec3(0.72, 0.72, 0.70);

float cycle_segment(vec2 p, vec2 a, vec2 b) {
	vec2 ab = b - a;
	return length(p - a - ab * clamp(dot(p - a, ab) / dot(ab, ab), 0.0, 1.0));
}

// Distance to the strokes of a bicycle seen from its right side: x forward, y up, wheels 1 apart.
float cycle_bicycle(vec2 p) {
	const vec2 REAR = vec2(-0.5, -0.22);
	const vec2 FRONT = vec2(0.5, -0.22);
	const vec2 CRANK = vec2(-0.08, -0.22);
	const vec2 SEAT = vec2(-0.21, 0.22);
	const vec2 HEAD = vec2(0.32, 0.22);
	float d = min(abs(length(p - REAR) - 0.29), abs(length(p - FRONT) - 0.29));
	d = min(d, cycle_segment(p, REAR, CRANK));
	d = min(d, cycle_segment(p, REAR, SEAT));
	d = min(d, cycle_segment(p, CRANK, vec2(-0.25, 0.36)));
	d = min(d, cycle_segment(p, CRANK, HEAD));
	d = min(d, cycle_segment(p, SEAT, HEAD));
	d = min(d, cycle_segment(p, FRONT, vec2(0.27, 0.44)));
	d = min(d, cycle_segment(p, vec2(0.27, 0.44), vec2(0.42, 0.46)));
	return min(d, cycle_segment(p, vec2(-0.36, 0.37), vec2(-0.15, 0.37)));
}

// Lays the split onto a sidewalk's paving. footprint_m is the metres a pixel covers across and
// noise a 0..1 value that wears the paint.
void cycle_path_paint(vec2 path_m, float width_m, float footprint_m, float noise,
		inout vec3 albedo, inout float roughness) {
	float px = max(footprint_m, 0.002);
	float riding = smoothstep(-0.5 * px, 0.5 * px, path_m.y);
	albedo *= mix(1.0, 0.62, riding);
	float paint = clamp((min(path_m.y + px * 0.5, CYCLE_LINE_HALF_M)
		- max(path_m.y - px * 0.5, -CYCLE_LINE_HALF_M)) / px, 0.0, 1.0);

	// One bicycle each way in every stretch, half a stretch apart.
	bool along = path_m.y > width_m * 0.5;
	float station = path_m.x / CYCLE_SYMBOL_SPACING_M + (along ? 0.0 : 0.5);
	vec2 off = vec2((fract(station) - 0.5) * CYCLE_SYMBOL_SPACING_M,
		path_m.y - width_m * (along ? 0.75 : 0.25));
	if (riding > 0.0 && all(lessThan(abs(off), CYCLE_SYMBOL_HALF_M)) && px < 0.25) {
		// Upright to the rider: up is ahead, and the bicycle's front to the rider's right.
		vec2 facing = along ? off : -off;
		vec2 p = vec2(facing.y / 0.52, facing.x / 1.20);
		float blur = max(px / 0.52, 0.01);
		paint = max(paint, 1.0 - smoothstep(0.045 - 0.5 * blur, 0.045 + 0.5 * blur, cycle_bicycle(p)));
	}
	paint *= 0.70 + 0.30 * smoothstep(0.15, 0.55, noise);
	albedo = mix(albedo, CYCLE_PAINT, paint);
	roughness = mix(roughness, 0.62, paint);
}
#endif
