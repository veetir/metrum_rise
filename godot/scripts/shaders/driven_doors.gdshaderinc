// SPDX-License-Identifier: GPL-3.0-or-later
// The rear doors of a driven close-up and the stretcher in its bay (docs/vehicles.md "The medics"), and
// a car's back doors for its passengers.
// Parts as tools/driven_closeup.py numbers them.
const int DOOR_LEFT = 9;
const int DOOR_RIGHT = 10;
const int STRETCHER_INSIDE = 11;
const int BACK_DOOR_LEFT = 18;
const int BACK_DOOR_RIGHT = 19;
// Radians a door swings when it is wide open.
const float DOOR_SWING = 1.75;
const float BACK_DOOR_SWING = 1.1;

// The hinges' x and z, the left one first.
uniform vec4 rear_hinges = vec4(0.0);
uniform float rear_open = 0.0;
// The medics have the stretcher.
uniform bool bay_is_empty = false;

// The back doors' hinges, x and z, and how far each is open, the left one first.
uniform vec4 back_hinges = vec4(0.0);
uniform vec2 back_open = vec2(0.0);

void swing_door(vec2 hinge, float angle, inout vec3 vertex, inout vec3 normal) {
	mat2 swing = mat2(vec2(cos(angle), sin(angle)), vec2(-sin(angle), cos(angle)));
	vertex.xz = hinge + swing * (vertex.xz - hinge);
	normal.xz = swing * normal.xz;
}

void open_rear(int part, inout vec3 vertex, inout vec3 normal) {
	if (part == STRETCHER_INSIDE && bay_is_empty) {
		vertex = vec3(0.0);
	} else if (part == DOOR_LEFT || part == DOOR_RIGHT) {
		bool left = part == DOOR_LEFT;
		vec2 hinge = left ? rear_hinges.xy : rear_hinges.zw;
		swing_door(hinge, rear_open * (left ? DOOR_SWING : -DOOR_SWING), vertex, normal);
	} else if (part == BACK_DOOR_LEFT) {
		swing_door(back_hinges.xy, back_open.x * BACK_DOOR_SWING, vertex, normal);
	} else if (part == BACK_DOOR_RIGHT) {
		swing_door(back_hinges.zw, -back_open.y * BACK_DOOR_SWING, vertex, normal);
	}
}
