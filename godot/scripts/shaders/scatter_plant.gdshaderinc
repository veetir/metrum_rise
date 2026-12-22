// SPDX-License-Identifier: GPL-3.0-or-later

// The junipers and spruce saplings scattered through forests, from the vegetation pack: three
// levels of one plant in one mesh, each vertex carrying (level, begin_m, end_m) in CUSTOM0, as the
// garden plants' tiers (garden_plant.gdshaderinc). Every plant picks its level by its own distance
// to the main camera and dissolves between neighbours over SCATTER_FADE of the switch distance.
// Colour and light are the forest floor's (vegetation_wind_cards.gdshader); they cast no shadow.
//
// The includer defines SCATTER_CUTOUT for the needle cards.

#include "res://scripts/shaders/vegetation_wind.gdshaderinc"
#include "res://scripts/shaders/terrain_stroke_change.gdshaderinc"

const float SCATTER_FADE = 1.2;

varying float canopy_light;
varying float shadow_keep;
varying flat vec2 keeps;
varying flat float cloud_sun;

void vertex() {
	vec3 origin = MODEL_MATRIX[3].xyz;
	float distance_m = distance(origin, MAIN_CAM_INV_VIEW_MATRIX[3].xyz);
	// The dither thresholds this level keeps, [x, y): what its successor has not taken yet, of
	// what it has taken from its predecessor.
	keeps = vec2(smoothstep(CUSTOM0.z, CUSTOM0.z * SCATTER_FADE, distance_m), CUSTOM0.y > 0.0
		? smoothstep(CUSTOM0.y, CUSTOM0.y * SCATTER_FADE, distance_m) : 2.0);
#ifndef SCATTER_CUTOUT
	// Wood takes no dither, as the canopy's: it changes at the middle of the switch.
	keeps = keeps.x <= 0.5 && 0.5 < keeps.y ? vec2(0.0, 2.0) : vec2(1.0);
#endif
	cloud_sun = vegetation_cloud_sun(origin);
	float gust;
	VERTEX += vegetation_wind_offset(origin.xz, COLOR.a, weather_wind.x, distance_m, VIEWPORT_SIZE, gust);
	canopy_light = vegetation_canopy_shade(origin.xz, distance_m, CANOPY_BASE_TOP_M);
#ifdef SCATTER_CUTOUT
	canopy_light *= vegetation_gust_sheen(gust);
#endif
	shadow_keep = vegetation_shadow_keep(distance_m);
	// A level the plant draws no pixel of collapses and is never rasterised.
	if (keeps.x >= min(keeps.y, 1.0)) {
		VERTEX = origin;
	}
	VERTEX.y += terrain_stroke_change_at(origin.xz);
}
