// SPDX-License-Identifier: GPL-3.0-or-later

shader_type spatial;
render_mode unshaded, cull_front, depth_draw_never, depth_test_disabled, shadows_disabled;

// Where the taxi is to stop (docs/vehicles.md "Jobs"): the kerb and the lane beside it light up. A box
// round it whose back faces cover every pixel it could light; each pixel finds its surface in the
// depth buffer, so the light lies on road, markings and kerb as they are, never above or below them.

uniform sampler2D depth_texture : hint_depth_texture, filter_nearest;
uniform sampler2D screen_texture : hint_screen_texture, filter_nearest;
uniform vec3 colour : source_color = vec3(1.0);
// Half the stretch's width and length, metres. In the box's space x points to the kerb and -z ahead.
uniform vec2 half_m = vec2(1.6, 4.5);

// The light over the surface's own, and the least it gives in the dark.
const float GAIN = 2.6;
const float NIGHT = 0.06;
const float REACH_UP_M = 0.35;

varying flat mat4 to_bay;

void vertex() {
	to_bay = inverse(MODELVIEW_MATRIX);
}

void fragment() {
	vec4 view = INV_PROJECTION_MATRIX * vec4(SCREEN_UV * 2.0 - 1.0, texture(depth_texture, SCREEN_UV).r, 1.0);
	vec3 at = (to_bay * vec4(view.xyz / view.w, 1.0)).xyz;
	// A line of light along the kerb that spills over the lane and dies away towards both ends.
	float from_kerb = half_m.x - at.x;
	float ahead = (half_m.y - at.z) / (2.0 * half_m.y);
	float ends = smoothstep(0.0, 0.3, ahead) * (1.0 - smoothstep(0.7, 1.0, ahead));
	float line = exp(-pow(from_kerb / 0.13, 2.0));
	float spill = exp(-max(from_kerb, 0.0) / (half_m.x * 1.1)) * (1.0 - smoothstep(half_m.x * 1.4, half_m.x * 2.0, from_kerb))
		* smoothstep(-0.7, 0.0, from_kerb);
	// Slow swells run along it the way one drives.
	float swell = pow(0.5 + 0.5 * cos(TAU * (ahead * 1.5 - TIME * 0.55)), 3.0);
	float glow = ends * (line * (0.65 + 0.35 * swell) + spill * (0.55 + 0.40 * swell));
	glow *= 1.0 - smoothstep(REACH_UP_M * 0.6, REACH_UP_M, abs(at.y));
	vec3 under = texture(screen_texture, SCREEN_UV).rgb;
	float bright = dot(under, vec3(0.2126, 0.7152, 0.0722));
	ALBEDO = mix(under, colour * max(bright * GAIN, NIGHT), clamp(glow, 0.0, 0.95));
}
