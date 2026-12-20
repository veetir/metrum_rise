// The forest floor's impostor body (VEG-43), shared by floor_impostor.gdshader (one plant a
// layer) and floor_patch_impostor.gdshader (a patch of plants a layer), which set
// IMPOSTOR_FRAME_PX before including it: a camera-facing quad, cropped to the baked views around
// the view direction and blended over three of them, as the trees' impostors are
// (vegetation_impostor.gdshader), lit as the floor's cards are: the canopy's shade, the sun
// through the clouds, backlight, and a wrap where the baked normals under a texel disagree.

#include "res://scripts/shaders/vegetation_wind.gdshaderinc"
#include "res://scripts/shaders/vegetation_impostor.gdshaderinc"
#include "res://scripts/shaders/terrain_stroke_change.gdshaderinc"
#include "res://scripts/shaders/floor_fade.gdshaderinc"
#include "res://scripts/shaders/terrain_brush.gdshaderinc"
#include "res://scripts/shaders/vegetation_brush.gdshaderinc"

// Far draw origin, child width and four packed progress rows (zero width on individual cards).
instance uniform vec3 floor_children = vec3(0.0);
instance uniform vec4 floor_rows = vec4(0.0);
uniform float handoff_cell_m = 0.0;
// Water points jitter around lattice vertices, land around cell centres.
vec2 handoff_cell(vec2 xz) {
	float step_m = abs(handoff_cell_m);
	vec2 grid = xz / step_m;
	return (handoff_cell_m < 0.0 ? floor(grid + 0.5) : floor(grid) + 0.5) * step_m;
}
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
// Metres a quad laid on the ground (a patch, or a low mat's impostor) stands nearer along the
// view: a base, and a share of its distance. A land plant's upright impostor takes it too, so
// the floor's impostors keep their order among themselves.
const vec2 PATCH_PULL = vec2(0.15, 0.003);
// The most a floating pad's corner slides along the view onto its plane, in quad sizes: a view
// down to a degree above the water.
const float FLOAT_SLIDE = 50.0;
#ifdef FLOOR_IMPOSTOR_FLAT
// The far chunk's cover lattice (understory_floor.gd _far_cover_row: open ground, the floor's set
// and the stand ramp, 0 to 1) and its bounds (origin xz, size xz). A patch draws a pixel where a
// hash of its ground point's PATCH_FRAY_M cell lies under the cover there, so the floor frays
// into meadow and keeps off roads at about a plant's grain, as the plants do, not by its squares.
// Read bilinear: nearest, the fray followed the lattice's 1.5 m steps along every stand edge.
uniform sampler2D patch_cover : filter_linear, repeat_disable;
uniform vec4 patch_cover_bounds = vec4(0.0, 0.0, 1.0, 1.0);
const float PATCH_FRAY_M = 0.3;
// A PATCH_FRAY_M cell's hash, 0 to 1, salted, from 32-bit integer arithmetic. The sine hash it
// replaced took dot products near 6e6 at the far side of a 20 km map, where float32 steps by
// 0.5: its values fell into a lattice, and a floor at partial cover (beside exposed bedrock,
// VEG-48) drew a regular grid of dots.
float patch_fray_hash(vec2 cell, uint salt) {
	uvec2 p = uvec2(ivec2(cell));
	uint mixed = (p.x * 0x27d4eb2du) ^ (p.y * 0x165667b1u) ^ (salt * 0x9e3779b9u);
	mixed ^= mixed >> 15u;
	mixed *= 0x2c1b3c6du;
	mixed ^= mixed >> 12u;
	mixed *= 0x297a2d39u;
	mixed ^= mixed >> 15u;
	return float(mixed & 0xffffffu) / 16777215.0;
}
// The patch kept: a rounded square (superellipse of power 4) of PATCH_EDGE_M half-width, its rim
// ragged inward by up to PATCH_RAGGED of it per PATCH_FRAY_M cell, from a hash seeded per patch
// (INSTANCE_CUSTOM.w), so scattered patches overlap without straight seams.
const float PATCH_EDGE_M = 1.5;
const float PATCH_RAGGED = 0.2;
// The pixel's ground point in the patch's own frame (xy) and the patch's edge seed (z, the same
// at every corner): one varying, as the shader stands at the stage's limit.
varying vec3 patch_frame;
varying vec3 patch_ground;
#endif

// World XZ of the quad's point, where a brush footprint is drawn as on the ground under it.
varying vec2 brush_xz;
// Where the zoning overlay is read: a plant's foot (one colour a plant, as grass takes its root's)
// or, on a patch, the ground point under each pixel.
varying vec3 zoning_at;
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

#ifdef FLOOR_IMPOSTOR_FLAT
// The rotation that turns a patch's ground, the plane of height slope.x * x + slope.y * z in the
// patch's own frame (INSTANCE_CUSTOM.yz), level: the shortest turn of its normal n onto +y. The
// views were baked of a patch lying level and are looked up in this frame, so a patch on a slope
// shows the view of its ground the camera has, not the one of level ground at the camera's
// elevation. Looked up by elevation above the horizon, a slope faced from below took the bake's
// edge-on views, whose thin strips drew a dark band of spots across it.
mat3 ground_frame(vec2 slope) {
	vec3 n = normalize(vec3(-slope.x, 1.0, -slope.y));
	// Rodrigues for axis n x y = (-n.z, 0, n.x): I + K + K^2 / (1 + n.y), K its cross matrix.
	mat3 k = mat3(vec3(0.0, n.x, 0.0), vec3(-n.x, 0.0, -n.z), vec3(0.0, n.z, 0.0));
	return mat3(1.0) + k + k * k / (1.0 + n.y);
}
#endif

void vertex() {
	int layer = int(INSTANCE_CUSTOM.x + 0.5);
	vec4 bounds = texelFetch(layer_data, ivec2(64, layer), 0);
	vec3 centre = bounds.xyz;
	response = texelFetch(layer_data, ivec2(65, layer), 0).xyz;
	float size = bounds.w;
	// The frame the views are taken in: the plant's own, or a patch's ground (see ground_frame).
	mat3 to_frame = mat3(1.0);
#ifdef FLOOR_IMPOSTOR_FLAT
	to_frame = ground_frame(INSTANCE_CUSTOM.yz);
#endif
	vec3 camera_object = to_frame * (inverse(MODEL_MATRIX) * vec4(CAMERA_POSITION_WORLD, 1.0)).xyz;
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
#ifdef FLOOR_IMPOSTOR_FLAT
	// A patch is under half a metre tall: every corner slides along the view onto the ground, so
	// the quad lies on it and its depth and the shadows it samples are the ground's, not those of
	// points up to a few metres above it. The ground is the plane through the patch's foot at its
	// slope, level in the ground frame: on a level plane the rising ground hid it along its
	// contours. Bounded by the bounds both ways, so a grazing view's upper edge stays near the
	// patch. Then it stands PATCH_PULL nearer along the view, which the image does not see, against
	// the coarser ground the terrain draws far off; then back to the patch's own frame.
	VERTEX += view * clamp((FOOT_Y - VERTEX.y) / max(view.y, 0.001), -size, size);
	VERTEX += view * (PATCH_PULL.x + PATCH_PULL.y * length(camera_object - VERTEX));
	patch_frame = vec3(VERTEX.xz, INSTANCE_CUSTOM.w);
	VERTEX = transpose(to_frame) * VERTEX;
	view = transpose(to_frame) * view;
#else
	if (INSTANCE_CUSTOM.y > 1.5) {
		// A pad floating on the water (INSTANCE_CUSTOM.y 2; understory_floor.gd SURFACE_FORMS),
		// its instance at the height it floats: every corner slides along the view onto the
		// plane through it, unbounded but for a camera at the water's own level. The views are
		// orthographic, so the pad lies in its own plane, all of it above the water the near
		// levels float over. Standing, the near half of a pad's image sank under the surface and
		// the far half stood up to a tenth of a metre above it.
		VERTEX += view * clamp(-VERTEX.y / max(view.y, 0.02), -FLOAT_SLIDE * size, FLOAT_SLIDE * size);
	} else if (INSTANCE_CUSTOM.y > 0.5) {
		// A low mat that lies along the ground (lichen, moss, litter; INSTANCE_CUSTOM.y, its
		// transform already tilted to the slope): standing, a grazing view sank most of the quad
		// and the mats between 24 and 40 m left bare ground. It lies on its own ground plane as a
		// patch does, at its own bounds' centre height: on one plane for every mat the litter,
		// the most numerous, drew over the lichen that lies on it (VEG-51).
		VERTEX += view * clamp((centre.y - VERTEX.y) / max(view.y, 0.001), -size, size);
		VERTEX += view * (PATCH_PULL.x + PATCH_PULL.y * length(camera_object - VERTEX));
	} else {
		if (VERTEX.y < FOOT_Y) {
			VERTEX += view * min((FOOT_Y - VERTEX.y) / max(view.y, 0.001), size);
		}
		// The mats' pull too, so a shrub keeps standing in front of the litter and lichen it
		// grows from; without it the pulled mats covered crowberry and heather (VEG-51).
		VERTEX += view * (PATCH_PULL.x + PATCH_PULL.y * length(camera_object - VERTEX));
	}
	if (INSTANCE_CUSTOM.z > 0.0) {
		// An upright plant that sways (INSTANCE_CUSTOM.z its height, as its models' floor_sway_height_m)
		// bends its quad as its reduced model bends, by each corner's height, so the hand-over
		// keeps the motion.
		float scale = length(MODEL_MATRIX[1].xyz);
		vec3 bend = floor_wind_bend(MODEL_MATRIX[3].xz, VERTEX.y * scale, INSTANCE_CUSTOM.z * scale,
			distance(MODEL_MATRIX[3].xyz, MAIN_CAM_INV_VIEW_MATRIX[3].xyz), VIEWPORT_SIZE);
		VERTEX += transpose(mat3(MODEL_MATRIX)) * bend / (scale * scale);
	}
#endif
	NORMAL = view;
	normal_to_view = mat3(VIEW_MATRIX) * MODEL_NORMAL_MATRIX * transpose(to_frame);
	brush_xz = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xz;
#ifdef FLOOR_IMPOSTOR_FLAT
	zoning_at = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
#else
	zoning_at = MODEL_MATRIX[3].xyz;
#endif
#ifdef FLOOR_IMPOSTOR_FLAT
	patch_ground = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
	patch_ground.y = 0.0; // Signed child progress. Only xz carries position.
#endif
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
	vec3 root = MODEL_MATRIX[3].xyz;
	bool keep;
	if (handoff_cell_m == 0.0 || (floor_children.z > 0.0 && abs(floor_cut) == 1.0
			&& view_distance_m >= floor_fade_in_m.y + abs(handoff_cell_m))) {
		// Beyond one cell of the band the snapped root cannot cross back.
		keep = floor_fade_keeps(root, MAIN_CAM_INV_VIEW_MATRIX[3].xyz);
	} else {
		bool parent = floor_children.z > 0.0;
		vec2 band = parent ? floor_fade_in_m : floor_fade_m;
		vec2 anchor = handoff_cell(root.xz);
		float d = distance(vec3(anchor.x, root.y, anchor.y), MAIN_CAM_INV_VIEW_MATRIX[3].xyz);
		bool near_side = d < band.x || (d < band.y && floor_fade_hash(anchor) < 1.0 - smoothstep(band.x, band.y, d));
		if (parent && near_side) {
			ivec2 cell = ivec2(clamp((anchor - floor_children.xy) / floor_children.z, vec2(0.0), vec2(3.0)));
			int code = (int(floor_rows[cell.y]) >> (4 * cell.x)) & 15;
			float ready = float(code & 7) * 0.25;
#ifdef FLOOR_IMPOSTOR_FLAT
			// A single patch can span the whole close-up. During arrival
			// transfer small pieces of it, still culling complete cells here.
			keep = ready < 1.0;
			patch_ground.y = code >= 8 ? -ready : ready;
#else
			keep = (floor_rank(anchor) >= ready) != (code >= 8);
#endif
		} else if (parent) {
			keep = floor_fade_hash(root.xz) < 1.0 - smoothstep(floor_fade_m.x, floor_fade_m.y, view_distance_m);
		} else {
			keep = near_side && (floor_hold || floor_fade_hash(root.xz) >=
				floor_share(floor_fade_in_m, view_distance_m));
		}
#ifndef FLOOR_IMPOSTOR_FLAT
		keep = keep && floor_published(parent || handoff_cell_m > 0.0 ? root.xz : anchor);
#endif
	}
	if (!keep) {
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
#ifdef FLOOR_IMPOSTOR_FLAT
	// R frays natural gaps. G thins by the stable seed of a whole plant
	// cluster, so the built edge never acquires the fine stipple pattern.
	if (patch_ground.y != 0.0 || floor_cut < 1.0) {
		vec2 point = floor(patch_ground.xz * 10.0);
		float rank = patch_fray_hash(point, 1001u);
		if (!floor_published(point) || (patch_ground.y < 0.0 ? rank >= -patch_ground.y : rank < patch_ground.y)) {
			discard;
		}
	}
	vec2 cover = texture(patch_cover, (patch_ground.xz - patch_cover_bounds.xy) / patch_cover_bounds.zw).rg;
	vec2 cell = floor(patch_ground.xz / PATCH_FRAY_M);
	if (patch_frame.z >= cover.g || patch_fray_hash(cell, 0u) >= cover.r) {
		discard;
	}
	vec2 rim = abs(patch_frame.xy) / PATCH_EDGE_M;
	rim *= rim;
	// Seeded per patch: its INSTANCE_CUSTOM.w, thousandths 0 to 0.999 (understory_floor.gd).
	float ragged = patch_fray_hash(cell, uint(patch_frame.z * 1000.0 + 0.5) + 1u);
	if (sqrt(sqrt(dot(rim, rim))) > 1.0 - PATCH_RAGGED * ragged) {
		discard;
	}
#endif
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
	ALBEDO = foliage_colour(albedo.rgb) * canopy_light;
	BACKLIGHT = vegetation_backlight(albedo.rgb) * canopy_light * response.z;
	ROUGHNESS = response.y;
	SPECULAR = response.x;
	volume_wrap = clamp(volume_wrap_gain * spread, 0.0, 1.0);
	ALPHA = albedo.a;
	ALPHA_SCISSOR_THRESHOLD = 0.4;
	// The zoning overlay and brush footprint the ground and grass draw: the floor covers the
	// ground, so it carries them too.
	if (vegetation_brush_enabled) {
		apply_vegetation_brush(brush_xz, ALBEDO, EMISSION);
	}
	if (terrain_brush_enabled) {
		apply_terrain_brush((INV_VIEW_MATRIX * vec4(VERTEX, 1.0)).xyz, ALBEDO, EMISSION);
	}
}

void light() {
	float shadow = vegetation_shadow(ATTENUATION, LIGHT_IS_DIRECTIONAL, frame_uv2_layer.w);
	if (LIGHT_IS_DIRECTIONAL) {
		shadow *= cloud_sun;
	}
	DIFFUSE_LIGHT += vegetation_diffuse_light(NORMAL, LIGHT, LIGHT_COLOR, shadow, BACKLIGHT,
		volume_wrap);
}
