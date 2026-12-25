// SPDX-License-Identifier: GPL-3.0-or-later

shader_type spatial;
render_mode unshaded, blend_mix, cull_back, depth_draw_never, shadows_disabled, fog_disabled;

// The column of light over a place the helicopter is wanted at (docs/vehicles.md "Medical flights").

uniform vec3 colour : source_color = vec3(1.0);
uniform float strength = 0.5;

void fragment() {
	// Soft at its sides, and dying away upwards.
	float side = pow(abs(dot(NORMAL, VIEW)), 1.6);
	float up = pow(UV.y * 2.0, 0.8);
	ALBEDO = colour;
	ALPHA = clamp(side * up * strength, 0.0, 1.0);
}
