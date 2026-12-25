// SPDX-License-Identifier: GPL-3.0-or-later

// Where a street sweeper has been (docs/vehicles.md "Street sweeper", scripts/tools/street_sweeper.gd).
// The map is a square of tiles round the machine, each one layer, laid out so that a tile keeps its
// layer while it is near. A texel says when its ground was first swept (x) and last (y), on the
// sweeper's clock; 0 is never.
#ifndef STREET_SWEEP_INCLUDED
#define STREET_SWEEP_INCLUDED

global uniform sampler2DArray street_sweep_map : filter_nearest, repeat_disable;
// xz: the middle of the square; y: the clock now, s; w: how far the map reaches, m, 0 without one.
global uniform vec4 street_sweep;
// How dirty the city's streets are, 0 to 1.
global uniform float street_dirt;

const float SWEEP_TEXEL_M = 0.25;
// The water dries over this long.
const float SWEEP_DRY_S = 75.0;

vec2 sweep_texel(ivec2 cell) {
	ivec2 slot = (cell >> ivec2(7)) & ivec2(7);
	return texelFetch(street_sweep_map, ivec3(cell & ivec2(127), slot.y * 8 + slot.x), 0).rg;
}

bool sweep_reaches(vec2 world_xz) {
	vec2 off = abs(world_xz - street_sweep.xz);
	return max(off.x, off.y) < street_sweep.w;
}

// When the ground here was first swept, or 0.
float swept_at(vec2 world_xz) {
	return sweep_reaches(world_xz) ? sweep_texel(ivec2(floor(world_xz / SWEEP_TEXEL_M))).x : 0.0;
}

// x: how clean it is swept, y: how wet that left it, both 0 to 1 and smooth between texels.
vec2 street_swept(vec2 world_xz) {
	if (!sweep_reaches(world_xz)) {
		return vec2(0.0);
	}
	vec2 p = world_xz / SWEEP_TEXEL_M - 0.5;
	ivec2 i = ivec2(floor(p));
	vec2 f = fract(p);
	vec2 sum = vec2(0.0);
	for (int k = 0; k < 4; k++) {
		ivec2 o = ivec2(k & 1, k >> 1);
		vec2 texel = sweep_texel(i + o);
		float share = (o.x == 1 ? f.x : 1.0 - f.x) * (o.y == 1 ? f.y : 1.0 - f.y);
		if (texel.x > 0.0) {
			sum += share * vec2(1.0, 1.0 - smoothstep(0.15, 1.0, (street_sweep.y - texel.y) / SWEEP_DRY_S));
		}
	}
	return sum;
}
#endif
