shader_type spatial;
render_mode cull_disabled;

// The forest floor's far level (VEG-43): each plant past its impostor switch is one camera-facing
// quad, cropped to the baked views around the view direction and blended over three of them, as
// the trees' impostors are (vegetation_impostor.gdshader). Baked by the vegetation repository's
// tools/bake_floor_impostors.py from the reduced model it replaces, one array layer per floor model
// (understory_floor.gd impostor_models), and lit as the floor's cards are: the canopy's shade, the
// sun through the clouds, backlight, and a wrap where the baked normals under a texel disagree.

#define IMPOSTOR_FRAME_PX 32.0
#include "res://scripts/shaders/vegetation_wind.gdshaderinc"
#include "res://scripts/shaders/vegetation_impostor.gdshaderinc"
#include "res://scripts/shaders/terrain_stroke_change.gdshaderinc"
#include "res://scripts/shaders/floor_fade.gdshaderinc"

uniform sampler2DArray albedo_atlas : source_color, filter_linear_mipmap, repeat_disable;
uniform sampler2DArray normal_atlas : filter_linear_mipmap, repeat_disable;
// One row per layer: texels 0-63 each baked view's coverage rectangle (frame UV), texel 64 the
// model's bounds centre (xyz) and the diameter its frames span (w), texel 65 its source material's
// response: specular (x), roughness (y) and backlight (z), cards (0, 1, 1) and the opaque mats
// (0.5, 0.92, 0), whose window material reflects the sky and transmits nothing.
uniform sampler2D layer_data : filter_nearest, repeat_disable;
// Wrap of the diffuse term by how far the baked normals under a texel disagree; see the trees'
// volume_wrap_gain.
uniform float volume_wrap_gain = 1.0;
// The height, in the plant's own frame, below which a quad corner would stand in the ground.
const float FOOT_Y = 0.02;

// Frame UVs 0 (xy) and 1 (zw).
varying vec4 frame_uv01;
// Frame UV 2 (xy), the array layer (z) and the shadow keep (w).
varying vec4 frame_uv2_layer;
// Atlas cells 0 (xy) and 1 (zw), and cell 2.
varying flat vec4 cells01;
varying flat vec2 cell2;
varying flat vec3 weights;
varying float canopy_light;
varying float volume_wrap;
varying flat float cloud_sun;
// The layer's specular (x), roughness (y) and backlight share (z).
varying flat vec3 response;

// Baked object-space normals to view space, for this instance (the fragment stage of a MultiMesh
// sees the node's normal matrix, not the instance's).
varying flat mat3 normal_to_view;

void vertex() {
	int layer = int(INSTANCE_CUSTOM.x + 0.5);
	vec4 bounds = texelFetch(layer_data, ivec2(64, layer), 0);
	vec3 centre = bounds.xyz;
	response = texelFetch(layer_data, ivec2(65, layer), 0).xyz;
	float size = bounds.w;
	vec3 camera_object = (inverse(MODEL_MATRIX) * vec4(CAMERA_POSITION_WORLD, 1.0)).xyz;
	vec3 view = normalize(camera_object - centre);
	vec2 f = (hemi_encode(view) * 0.5 + 0.5) * 8.0 - 0.5;
	vec2 base = floor(f);
	vec2 part = fract(f);
	vec2 cell0;
	if (part.x + part.y < 1.0) {
		cell0 = base;
		weights = vec3(1.0 - part.x - part.y, part.x, part.y);
	} else {
		cell0 = base + vec2(1.0);
		weights = vec3(part.x + part.y - 1.0, 1.0 - part.y, 1.0 - part.x);
	}
	cell0 = clamp(cell0, vec2(0.0), vec2(7.0));
	vec2 cell1 = clamp(base + vec2(1.0, 0.0), vec2(0.0), vec2(7.0));
	cell2 = clamp(base + vec2(0.0, 1.0), vec2(0.0), vec2(7.0));
	vec3 right = cross(vec3(0.0, 1.0, 0.0), view);
	right = dot(right, right) > 0.000001 ? normalize(right) : vec3(1.0, 0.0, 0.0);
	vec3 up = cross(view, right);
	float quad_m = size * length(MODEL_MATRIX[0].xyz);
	float pixel_m = 2.0 * distance((MODEL_MATRIX * vec4(centre, 1.0)).xyz, CAMERA_POSITION_WORLD)
		/ (PROJECTION_MATRIX[1][1] * VIEWPORT_SIZE.y);
	float pad = impostor_crop_pad(pixel_m / quad_m);
	vec4 crop = vec4(1.0e9, 1.0e9, -1.0e9, -1.0e9);
	for (int i = 0; i < 3; i++) {
		vec2 cell = i == 0 ? cell0 : (i == 1 ? cell1 : cell2);
		vec4 rect = texelFetch(layer_data, ivec2(int(cell.x) + 8 * int(cell.y), layer), 0);
		crop = impostor_crop(crop, right, up, cell, rect, pad);
	}
	vec3 offset = impostor_crop_offset(crop, right, up, UV);
	VERTEX = centre + offset * size;
	// A floor plant's centre lies at the ground, so the quad's lower half sank into the terrain and a
	// mat drew half its cover. A corner under the plant's foot slides toward the camera along the
	// view until it stands on it: the views are orthographic along the view, so it samples the same
	// texels, and the quad tilts out of the ground. The slide is bounded by the bounds, which leaves
	// a grazing view's lower edge in the ground. Writing each pixel's baked depth instead cost the
	// early depth test and doubled an eye-level forest frame.
	if (VERTEX.y < FOOT_Y) {
		VERTEX += view * min((FOOT_Y - VERTEX.y) / max(view.y, 0.001), size);
	}
	NORMAL = view;
	normal_to_view = mat3(VIEW_MATRIX) * MODEL_NORMAL_MATRIX;
	frame_uv01 = vec4(project_frame(offset, cell0), project_frame(offset, cell1));
	cells01 = vec4(cell0, cell1);
	float view_distance_m = distance(MODEL_MATRIX[3].xyz, MAIN_CAM_INV_VIEW_MATRIX[3].xyz);
	frame_uv2_layer = vec4(project_frame(offset, cell2), float(layer), vegetation_shadow_keep(view_distance_m));
	cloud_sun = vegetation_cloud_sun(MODEL_MATRIX[3].xyz);
	// Ground cover, as the floor's cards: no base shade under a trunk.
	canopy_light = vegetation_canopy_shade(MODEL_MATRIX[3].xz, view_distance_m, CANOPY_BASE_TOP_M);
	float stroke_lift = terrain_stroke_change_at(MODEL_MATRIX[3].xz);
	if (stroke_lift != 0.0) {
		VERTEX += inverse(mat3(MODEL_MATRIX)) * vec3(0.0, stroke_lift, 0.0);
	}
	// The plant's reduced model still draws it, or the ring has dropped it.
	if (!floor_fade_keeps(MODEL_MATRIX[3].xyz, MAIN_CAM_INV_VIEW_MATRIX[3].xyz)) {
		VERTEX = vec3(0.0);
	}
}

// The last independent mip of a view: a coarser one would read the neighbouring views.
float frame_lod(vec2 uv) {
	float footprint = max(length(dFdx(uv)), length(dFdy(uv))) * FRAME_PX;
	return clamp(log2(max(footprint, 1.0)), 0.0, log2(FRAME_PX));
}

vec3 atlas_uv(vec2 uv, vec2 cell, float mip) {
	float inset = 0.5 * exp2(mip) / FRAME_PX;
	return vec3((cell + clamp(uv, vec2(inset), vec2(1.0 - inset))) / 8.0, frame_uv2_layer.z);
}

// Each integer mip clamped to its own frame, then blended (see vegetation_impostor.gdshader).
vec4 atlas_sample(sampler2DArray atlas, vec2 uv, vec2 cell, float lod) {
	float lo = floor(lod);
	float hi = min(lo + 1.0, log2(FRAME_PX));
	return mix(textureLod(atlas, atlas_uv(uv, cell, lo), lo),
		textureLod(atlas, atlas_uv(uv, cell, hi), hi), fract(lod));
}

void fragment() {
	float lod0 = frame_lod(frame_uv01.xy);
	float lod1 = frame_lod(frame_uv01.zw);
	float lod2 = frame_lod(frame_uv2_layer.xy);
	vec4 albedo = atlas_sample(albedo_atlas, frame_uv01.xy, cells01.xy, lod0) * weights.x
		+ atlas_sample(albedo_atlas, frame_uv01.zw, cells01.zw, lod1) * weights.y
		+ atlas_sample(albedo_atlas, frame_uv2_layer.xy, cell2, lod2) * weights.z;
	vec3 n = (atlas_sample(normal_atlas, frame_uv01.xy, cells01.xy, lod0).xyz * weights.x
		+ atlas_sample(normal_atlas, frame_uv01.zw, cells01.zw, lod1).xyz * weights.y
		+ atlas_sample(normal_atlas, frame_uv2_layer.xy, cell2, lod2).xyz * weights.z) * 2.0 - 1.0;
	float spread = 1.0 - clamp(length(n), 0.0, 1.0);
	NORMAL = normalize(normal_to_view * normalize(n + vec3(0.0, 0.0001, 0.0)));
	ALBEDO = albedo.rgb * canopy_light;
	BACKLIGHT = vegetation_backlight(albedo.rgb) * canopy_light * response.z;
	ROUGHNESS = response.y;
	SPECULAR = response.x;
	volume_wrap = clamp(volume_wrap_gain * spread, 0.0, 1.0);
	ALPHA = albedo.a;
	ALPHA_SCISSOR_THRESHOLD = 0.4;
}

void light() {
	float shadow = vegetation_shadow(ATTENUATION, LIGHT_IS_DIRECTIONAL, frame_uv2_layer.w);
	if (LIGHT_IS_DIRECTIONAL) {
		shadow *= cloud_sun;
	}
	DIFFUSE_LIGHT += vegetation_diffuse_light(NORMAL, LIGHT, LIGHT_COLOR, shadow, BACKLIGHT,
		volume_wrap);
}
