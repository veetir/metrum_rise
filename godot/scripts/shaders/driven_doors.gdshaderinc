// SPDX-License-Identifier: GPL-3.0-or-later
// The rear doors of a driven close-up and the stretcher in its bay (docs/vehicles.md "The medics").
// Parts as tools/driven_closeup.py numbers them.
const int DOOR_LEFT = 9;
const int DOOR_RIGHT = 10;
const int STRETCHER_INSIDE = 11;
// Radians a door swings when it is wide open.
const float DOOR_SWING = 1.75;

// The hinges' x and z, the left one first.
uniform vec4 rear_hinges = vec4(0.0);
uniform float rear_open = 0.0;
// The medics have the stretcher.
uniform bool bay_is_empty = false;

void open_rear(int part, inout vec3 vertex, inout vec3 normal) {
	if (part == STRETCHER_INSIDE && bay_is_empty) {
		vertex = vec3(0.0);
	} else if (part == DOOR_LEFT || part == DOOR_RIGHT) {
		bool left = part == DOOR_LEFT;
		vec2 hinge = left ? rear_hinges.xy : rear_hinges.zw;
		float angle = rear_open * (left ? DOOR_SWING : -DOOR_SWING);
		mat2 swing = mat2(vec2(cos(angle), sin(angle)), vec2(-sin(angle), cos(angle)));
		vertex.xz = hinge + swing * (vertex.xz - hinge);
		normal.xz = swing * normal.xz;
	}
}
