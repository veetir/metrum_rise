shader_type spatial;
render_mode cull_back;

// A person seen from near (walker_figure.gd): skinned, one surface, UV.x says which piece of clothing
// or skin a vertex is and COLOR shades it.
const int SLOTS = 12;
uniform vec4 colours[SLOTS] : source_color;
uniform float specular = 0.35;

varying flat vec3 paint;

// Godot's lighting with the cloud shadow on the sun; reads `specular`.
#include "res://scripts/shaders/standard_light.gdshaderinc"
#include "res://scripts/shaders/street_lamp_light.gdshaderinc"

void vertex() {
	paint = colours[clamp(int(UV.x * 16.0), 0, SLOTS - 1)].rgb;
}

void fragment() {
	ALBEDO = paint * COLOR.rgb;
	ROUGHNESS = 0.85;
	METALLIC = 0.0;
	standard_light_cloud_sun = standard_light_cloud(VERTEX, INV_VIEW_MATRIX);
	EMISSION += ALBEDO * street_lamp_surface(VERTEX, NORMAL, TANGENT, BINORMAL, NORMAL_MAP,
		NORMAL_MAP_DEPTH, INV_VIEW_MATRIX, CAMERA_POSITION_WORLD);
}
