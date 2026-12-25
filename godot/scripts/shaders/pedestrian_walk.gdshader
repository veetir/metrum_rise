shader_type spatial;
render_mode cull_back;

// VAT: width=num_verts, height=num_frames
// Each pixel = (delta_x, delta_y, delta_z, 1.0) in Godot Y-up model space.
uniform sampler2D vat_texture : hint_default_black, filter_nearest;
// The run, in the same layout and phase: only the walker the player steers has it (`tools/walker_run.py`).
uniform sampler2D run_texture : hint_default_black, filter_nearest;
uniform sampler2D albedo_texture : source_color, filter_nearest;
uniform float     num_frames  = 30.0;
uniform vec3      albedo_tint = vec3(1.0, 1.0, 1.0);
// Palette texels recoloured per walker from INSTANCE_CUSTOM.y: top, trousers, hair (-1: none).
uniform ivec3     garment_slots = ivec3(-1);
// Working clothes over the palette's top and trousers, with reflective bands; alpha 0 for none.
uniform vec4      uniform_top : source_color = vec4(0.0);
uniform vec4      uniform_trousers : source_color = vec4(0.0);
// How far the back is bent forward, radians: a medic in a low doorway.
uniform float     bow = 0.0;
uniform int       debug_mode  = 0;
uniform bool      reverse_phase = false;
// The walkers' draw distance fade band from the camera, metres (agents.gd sets it from Rust).
uniform vec2      draw_fade_m = vec2(1.0e9, 2.0e9);

varying float vat_id_debug;
varying float vat_offset_debug;
varying flat float draw_fade;
varying flat float look;
// The height in the rest pose and the distance from the middle, for working clothes.
varying float rest_y;
varying float rest_out;

// Everyday colours, sRGB; a walker's look picks one of each.
const int TOP_COUNT = 14;
const vec3 TOPS[TOP_COUNT] = vec3[](
	vec3(0.16, 0.22, 0.36), vec3(0.86, 0.86, 0.84), vec3(0.12, 0.12, 0.13),
	vec3(0.58, 0.16, 0.16), vec3(0.20, 0.36, 0.24), vec3(0.75, 0.60, 0.22),
	vec3(0.44, 0.60, 0.75), vec3(0.48, 0.48, 0.48), vec3(0.40, 0.12, 0.18),
	vec3(0.75, 0.67, 0.55), vec3(0.16, 0.44, 0.44), vec3(0.80, 0.44, 0.20),
	vec3(0.55, 0.42, 0.62), vec3(0.30, 0.30, 0.34));
const int BOTTOM_COUNT = 6;
const vec3 BOTTOMS[BOTTOM_COUNT] = vec3[](
	vec3(0.20, 0.28, 0.42), vec3(0.14, 0.18, 0.28), vec3(0.10, 0.10, 0.11),
	vec3(0.58, 0.53, 0.40), vec3(0.35, 0.35, 0.37), vec3(0.35, 0.26, 0.18));
const int HAIR_COUNT = 6;
const vec3 HAIRS[HAIR_COUNT] = vec3[](
	vec3(0.08, 0.07, 0.06), vec3(0.22, 0.14, 0.09), vec3(0.37, 0.25, 0.16),
	vec3(0.72, 0.59, 0.37), vec3(0.59, 0.57, 0.55), vec3(0.43, 0.20, 0.12));

// A look's digit `salt` picks an entry from a list of `count`.
int pick(float walker_look, float salt, int count) {
	return min(int(fract(walker_look * salt) * float(count)), count - 1);
}
uniform float specular = 0.5;

// Godot's lighting with the cloud shadow on the sun; reads `specular`.
#include "res://scripts/shaders/standard_light.gdshaderinc"
#include "res://scripts/shaders/agent_draw_fade.gdshaderinc"

// Phase [0,1] → a position between two baked rows; blend the pair so the legs move
// smoothly between the cycle's 30 baked poses instead of snapping from one to the next.
vec3 clip_offset(sampler2D clip, float vat_u, float phase) {
	float frame = phase * (num_frames - 1.0);
	float row0 = floor(frame);
	float row1 = min(row0 + 1.0, num_frames - 1.0);
	vec3 offset0 = texture(clip, vec2(vat_u, (row0 + 0.5) / num_frames)).rgb;
	vec3 offset1 = texture(clip, vec2(vat_u, (row1 + 0.5) / num_frames)).rgb;
	return mix(offset0, offset1, frame - row0);
}

vec3 walk_offset(float vat_u, float phase) {
	return clip_offset(vat_texture, vat_u, phase);
}

void vertex() {
	// walk_phase [0..1] passed from Rust via INSTANCE_CUSTOM.x
	float phase = reverse_phase ? fract(1.0 - INSTANCE_CUSTOM.x) : INSTANCE_CUSTOM.x;

	// UV2.x encodes the geometric vertex index as (vi + 0.5) / num_verts.
	// This is baked into the GLTF by bake_vat_blend.py via a "UVMap_VertexID" layer.
	float vat_u = UV2.x;

	vec3 offset = walk_offset(vat_u, phase);
	// INSTANCE_CUSTOM.w: the walker the player steers (walker_body.gd). Below 0 the poses are drawn in
	// for a slow walk, to standing at -1 (the mean pose stands); up to 0.1 drawn out for a brisk one;
	// over 1 it is the share of the run plus 1. Below -1 they stand bent over in pain, wholly at -2.
	float running = max(INSTANCE_CUSTOM.w - 1.0, 0.0);
	float reach = clamp(INSTANCE_CUSTOM.w, -1.0, 0.1);
	float pain = clamp(-1.0 - INSTANCE_CUSTOM.w, 0.0, 1.0);
	if (reach != 0.0) {
		vec3 mean_pose = 0.5 * (walk_offset(vat_u, 0.26) + walk_offset(vat_u, 0.76));
		offset = mean_pose + (offset - mean_pose) * (1.0 + reach);
		offset.y += 0.08 * min(reach, 0.0);
	}
	if (running > 0.0) {
		offset = mix(offset, clip_offset(run_texture, vat_u, phase), running);
	}
	// INSTANCE_CUSTOM.z: standing still with the right arm up, waving. The mean of two opposite
	// steps has both feet side by side.
	if (INSTANCE_CUSTOM.z > 0.0) {
		vec3 standing = 0.5 * (walk_offset(vat_u, 0.26) + walk_offset(vat_u, 0.76));
		standing.y -= 0.08;
		offset = mix(offset, standing, INSTANCE_CUSTOM.z);
	}
	// The right arm in the rest pose: all of the shoulder, below it only skin (the palette's first
	// texel), as the clothes hang beside the hand.
	float out_m = -VERTEX.x;
	float arm = VERTEX.y > 1.2 ? step(VERTEX.y, 1.45) * smoothstep(0.13, 0.2, out_m)
		: step(UV.x, 0.15) * step(0.63, VERTEX.y) * step(VERTEX.y > 0.8 ? 0.14 : 0.18, out_m);
	rest_y = VERTEX.y;
	rest_out = abs(VERTEX.x);
	// Below 0 of INSTANCE_CUSTOM.z both arms hold a stretcher (medic_crew.gd), turned forward from
	// hanging by that much under -1, radians.
	bool holds = INSTANCE_CUSTOM.z < 0.0;
	if (holds) {
		out_m = abs(VERTEX.x);
		arm = VERTEX.y > 1.2 ? step(VERTEX.y, 1.45) * smoothstep(0.13, 0.2, out_m)
			: step(UV.x, 0.15) * step(0.63, VERTEX.y) * step(VERTEX.y > 0.8 ? 0.14 : 0.18, out_m);
		vec3 standing = 0.5 * (walk_offset(vat_u, 0.26) + walk_offset(vat_u, 0.76));
		offset = mix(offset, standing, arm);
	}
	vat_id_debug = vat_u;
	vat_offset_debug = length(offset);
	if (debug_mode != 1 && debug_mode != 2) {
		VERTEX += offset;
	}
	if (INSTANCE_CUSTOM.z > 0.0) {
		const vec2 SHOULDER = vec2(-0.2, 1.4);
		float angle = -INSTANCE_CUSTOM.z * arm * (2.6 + 0.3 * sin(TIME * 7.0));
		mat2 turn = mat2(vec2(cos(angle), sin(angle)), vec2(-sin(angle), cos(angle)));
		VERTEX.xy = SHOULDER + turn * (VERTEX.xy - SHOULDER);
		NORMAL.xy = turn * NORMAL.xy;
	}
	if (holds) {
		const vec2 HELD = vec2(1.4, 0.0);
		float angle = (-1.0 - INSTANCE_CUSTOM.z) * arm;
		mat2 turn = mat2(vec2(cos(angle), -sin(angle)), vec2(sin(angle), cos(angle)));
		VERTEX.yz = HELD + turn * (VERTEX.yz - HELD);
		NORMAL.yz = turn * NORMAL.yz;
	}
	float bent = bow;
	if (pain > 0.0) {
		// The right forearm across the belly.
		const vec3 ELBOW = vec3(-0.22, 1.12, 0.02);
		float fore = pain * arm * (1.0 - smoothstep(1.06, 1.16, rest_y));
		float up = 1.45 * fore;
		float across = 1.05 * fore;
		mat3 raise = mat3(vec3(1.0, 0.0, 0.0), vec3(0.0, cos(up), -sin(up)), vec3(0.0, sin(up), cos(up)));
		mat3 fold = mat3(vec3(cos(across), 0.0, -sin(across)), vec3(0.0, 1.0, 0.0), vec3(sin(across), 0.0, cos(across)));
		VERTEX = ELBOW + fold * raise * (VERTEX - ELBOW);
		NORMAL = fold * raise * NORMAL;
		// The head hangs, the back breathes and the weight shifts from foot to foot.
		const vec2 NECK = vec2(1.48, 0.0);
		float nod = pain * (0.42 + 0.10 * sin(TIME * 0.9)) * smoothstep(1.44, 1.54, rest_y);
		mat2 hang = mat2(vec2(cos(nod), sin(nod)), vec2(-sin(nod), cos(nod)));
		VERTEX.yz = NECK + hang * (VERTEX.yz - NECK);
		NORMAL.yz = hang * NORMAL.yz;
		bent += pain * (0.38 + 0.045 * sin(TIME * 2.3) + 0.05 * sin(TIME * 0.7));
		VERTEX.x += pain * 0.045 * sin(TIME * 1.1) * smoothstep(0.1, 1.2, rest_y);
	}
	if (bent > 0.0) {
		const vec2 HIPS = vec2(0.92, 0.0);
		float angle = bent * smoothstep(0.80, 1.12, rest_y);
		mat2 bend = mat2(vec2(cos(angle), sin(angle)), vec2(-sin(angle), cos(angle)));
		VERTEX.yz = HIPS + bend * (VERTEX.yz - HIPS);
		NORMAL.yz = bend * NORMAL.yz;
	}
	look = INSTANCE_CUSTOM.y;
	draw_fade = agent_draw_fade(MODEL_MATRIX, MAIN_CAM_INV_VIEW_MATRIX, draw_fade_m);
	// Faded out: every triangle collapses to the origin and rasterizes nothing.
	if (draw_fade <= 0.0) {
		VERTEX = vec3(0.0);
	}
}

#include "res://scripts/shaders/street_lamp_light.gdshaderinc"

void fragment() {
	if (agent_draw_dropped(draw_fade, FRAGCOORD.xy)) {
		discard;
	}
	if (debug_mode == 2) {
		ALBEDO = vec3(vat_id_debug, fract(vat_id_debug * 32.0), 1.0 - vat_id_debug);
	} else if (debug_mode == 3) {
		float intensity = clamp(vat_offset_debug * 4.0, 0.0, 1.0);
		ALBEDO = mix(vec3(0.05, 0.08, 0.12), vec3(1.0, 0.2, 0.05), intensity);
	} else {
		ALBEDO = texture(albedo_texture, UV).rgb;
		// The palette is one texel per material: recolour this walker's clothes and hair.
		int slot = int(UV.x * float(textureSize(albedo_texture, 0).x));
		if (slot == garment_slots.x && uniform_top.a > 0.0) {
			float band = step(abs(rest_y - 1.0), 0.028) + step(abs(rest_y - 1.2), 0.028);
			ALBEDO = mix(uniform_top.rgb, vec3(0.62, 0.64, 0.58), band);
		} else if (uniform_trousers.a > 0.0 && (slot == garment_slots.y
				|| (slot == 0 && rest_y > 0.09 && rest_y < 0.9 && rest_out < (rest_y > 0.6 ? 0.17 : 1.0)))) {
			// Long legs, where the walker has shorts.
			ALBEDO = uniform_trousers.rgb;
		} else if (slot == garment_slots.x) {
			ALBEDO = pow(TOPS[pick(look, 1.0, TOP_COUNT)], vec3(2.2));
		} else if (slot == garment_slots.y) {
			ALBEDO = pow(BOTTOMS[pick(look, float(TOP_COUNT), BOTTOM_COUNT)], vec3(2.2));
		} else if (slot == garment_slots.z) {
			ALBEDO = pow(HAIRS[pick(look, float(TOP_COUNT * BOTTOM_COUNT), HAIR_COUNT)], vec3(2.2));
		}
		ALBEDO *= albedo_tint;
	}
	ROUGHNESS = 0.85;
	METALLIC  = 0.0;
	standard_light_cloud_sun = standard_light_cloud(VERTEX, INV_VIEW_MATRIX);
	EMISSION += ALBEDO * (1.0 - METALLIC) * street_lamp_surface(VERTEX, NORMAL, TANGENT, BINORMAL,
		NORMAL_MAP, NORMAL_MAP_DEPTH, INV_VIEW_MATRIX, CAMERA_POSITION_WORLD);
}
