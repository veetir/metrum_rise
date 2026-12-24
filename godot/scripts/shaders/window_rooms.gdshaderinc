// SPDX-License-Identifier: GPL-3.0-or-later

// What is seen in a building's windows (`RENDER-117`): behind each a room the view ray is traced
// into, with its own walls, furniture, curtains, lamp and hours, all picked by where the window is
// in the building and by the building's saved schedule. No room exists: each is a box worked out
// for the pixels of its glass. window_rooms.gd bakes the windows' rectangles into CUSTOM0; a mesh
// without them (the asset editor's preview) has windows of one size in a grid.

#ifndef WINDOW_ROOMS_INCLUDED
#define WINDOW_ROOMS_INCLUDED

#include "res://scripts/shaders/window_schedule.gdshaderinc"

// Homes whose window is wider than this, metres, have more rooms behind it. A business is one hall.
const float ROOM_MOST_M = 4.5;
const float STOREY_MOST_M = 4.0;
// The size of a pixel on the wall, metres, over which a room goes over into its mean colour.
const vec2 ROOM_DETAIL_M = vec2(0.05, 0.22);
// A lit room's mean light at the reference brightness.
const float ROOM_LIGHT = 1.0;
// How much of the daylight on the pane the room behind it gives back.
const float ROOM_DAYLIGHT = 0.3;

varying vec3 room_at;
varying vec3 room_eye;
varying vec3 room_facing;
varying flat vec4 room_window;
varying flat vec4 room_schedule;
varying flat vec2 room_clock;

vec4 room_hash(vec4 key) {
	vec4 p = fract(key * vec4(0.1031, 0.1030, 0.0973, 0.1099));
	p += dot(p, p.wzxy + 33.33);
	return fract((p.xxyz + p.yzzw) * p.zywx);
}

// `rgb` the light the room sends out, and in `day` what it and its curtains look like by daylight.
// `tilt` leans the pane a little, as no two panes hang alike.
vec3 window_room(vec3 tint, float strength, out vec3 day, out vec2 tilt) {
	vec3 facing = normalize(room_facing);
	vec3 along = normalize(cross(vec3(0.0, 1.0, 0.0), facing));
	vec2 at = vec2(dot(room_at, along), room_at.y);
	vec2 pane = fwidth(at);
	bool business = room_schedule.w > 2.5;
	vec4 window = room_window;
	if (window.z <= 0.0) {
		window.zw = vec2(2.4, 2.8);
		window.xy = (floor(at / window.zw) + 0.5) * window.zw;
	}
	vec2 rooms = max(round(window.zw / vec2(3.0, 2.8)), vec2(1.0));
	rooms = mix(vec2(1.0), rooms, greaterThan(window.zw, vec2(business ? 1.0e3 : ROOM_MOST_M, STOREY_MOST_M)));
	vec2 low = window.xy - window.zw * 0.5;
	window.zw /= rooms;
	window.xy = low + (clamp(floor((at - low) / window.zw), vec2(0.0), rooms - 1.0) + 0.5) * window.zw;

	// Whole numbers that no tier's few centimetres of difference tip over.
	vec4 key = vec4(floor(window.xy * vec2(2.0, 1.0) + vec2(0.63, 0.0)), round(facing.xz * 2.0) * vec2(3.0, 9.0) + 40.0)
		+ vec4(room_schedule.xyz * vec3(37.0, 53.0, 71.0), 11.0);
	vec4 pick = room_hash(key);
	vec4 look = room_hash(key.wxyz + 17.0);
	vec4 more = room_hash(key.zwxy + 41.0);
	tilt = more.xy - 0.5;

	// Its hours: a home's rooms go on and off one by one, some stay dark; of a home awake all night
	// one in four stays lit. A business is lit as a whole but for a few back rooms.
	vec4 hours = room_schedule;
	float used = 1.0;
	if (business) {
		used = step(pick.x, 0.93);
	} else {
		hours.x -= 2.5 * pick.y;
		hours.y = max(hours.y - 1.6 * pick.z * pick.z, 21.5);
		hours.z += 0.9 * pick.w;
		hours.w = room_schedule.w > 1.5 && pick.x < 0.25 ? 2.0 : min(room_schedule.w, 1.0);
		used = step(pick.x, 0.88);
	}
	float on = used * window_activity(hours, room_clock.x, room_clock.y);
	vec3 lamp = tint * mix(vec3(1.0, 0.86, 0.68), vec3(1.0, 1.16, 1.42), business ? 0.35 + 0.4 * look.x : look.x * look.x);
	lamp *= strength * on * ROOM_LIGHT * (business ? mix(0.9, 1.15, look.y) : mix(0.8, 2.0, look.y));

	// Wallpaper and paint: warm white, straw, grey blue, sage, dusty red.
	vec3 wall = look.z < 0.4 ? vec3(0.62, 0.57, 0.49) : look.z < 0.6 ? vec3(0.60, 0.50, 0.32)
		: look.z < 0.75 ? vec3(0.36, 0.43, 0.50) : look.z < 0.9 ? vec3(0.40, 0.46, 0.35) : vec3(0.52, 0.38, 0.26);
	if (business) {
		wall = vec3(0.60, 0.59, 0.56);
	}
	vec3 mean_light = wall * 0.7;
	vec3 mean_day = wall * 0.5;

	vec3 light = mean_light;
	day = mean_day;
	float detail = 1.0 - smoothstep(ROOM_DETAIL_M.x, ROOM_DETAIL_M.y, max(pane.x, pane.y));
	if (detail > 0.0) {
		// The room's frame: x along the wall from the window's middle, y up, z inwards.
		vec3 way = normalize(room_at - room_eye);
		way = vec3(dot(way, along), way.y, max(-dot(way, facing), 0.02));
		vec3 from = vec3(at.x - window.x, at.y, 0.0);
		float side = max(window.z * 0.5 + 0.5, 1.8);
		float ground = min(window.y - window.w * 0.5, window.y - 1.35);
		float top = max(window.y + window.w * 0.5 + 0.2, window.y + 1.2);
		float back = business ? 6.0 : mix(2.8, 4.4, look.w);
		vec3 far = vec3(way.x > 0.0 ? side : -side, way.y > 0.0 ? top : ground, back);
		vec3 reach = (far - from) / vec3(abs(way.x) < 1e-4 ? 1e-4 : way.x, abs(way.y) < 1e-4 ? 1e-4 : way.y, way.z);
		float away = min(min(abs(reach.x), abs(reach.y)), reach.z);
		vec3 hit = from + way * away;
		vec3 surface = wall;
		if (away == abs(reach.y)) {
			surface = way.y > 0.0 ? vec3(0.72, 0.70, 0.66) : business ? vec3(0.30, 0.29, 0.27) : vec3(0.27, 0.17, 0.10);
		} else if (away == reach.z) {
			// A door or a picture on the far wall.
			vec2 thing = vec2(hit.x - (more.z - 0.5) * side * 1.3, hit.y - ground);
			if (more.w < 0.45 ? abs(thing.x) < 0.45 && thing.y < 2.05
					: abs(thing.x) < 0.5 && abs(thing.y - 1.6) < 0.32) {
				surface = more.w < 0.45 ? wall * 0.55 + 0.1 : mix(vec3(0.16, 0.2, 0.22), vec3(0.4, 0.25, 0.14), look.x);
			}
		} else {
			surface *= 0.85;
		}
		// Furniture halfway in: a sofa or a shelf, or a business's machines and shelves.
		float stand = back * 0.55;
		vec3 piece = from + way * (stand / way.z);
		float tall = business ? mix(0.8, 1.7, fract(sin(floor(piece.x / 0.9) * 7.3 + look.w * 30.0) * 91.7)) : (look.y < 0.6 ? 0.85 : 1.7);
		float wide = business ? side : 0.55 + 0.5 * pick.w;
		if (stand / way.z < away && piece.y < ground + tall && abs(piece.x - (business ? 0.0 : (pick.y - 0.5) * side)) < wide) {
			hit = piece;
			surface = mix(vec3(0.12, 0.13, 0.15), vec3(0.32, 0.20, 0.13), pick.z);
			if (business) {
				// Shelves, racks and machines, each a grey of its own, with boards across.
				float unit = floor(piece.x / 0.9);
				surface = mix(vec3(0.13, 0.14, 0.15), vec3(0.42, 0.40, 0.36), fract(sin(unit * 12.99 + look.w * 40.0) * 43.7))
					* mix(1.0, 0.55, step(0.82, fract((piece.y - ground) / 0.45)));
			}
		}
		vec3 bulb = vec3((pick.z - 0.5) * side * 0.8, top - 0.45, back * 0.45);
		vec3 off = hit - bulb;
		light = surface * (business ? 0.75 + 0.5 / (1.0 + 0.3 * dot(off, off)) : 0.22 + 1.9 / (1.0 + 1.3 * dot(off, off)));
		// The shade of the lamp itself.
		vec3 towards = bulb - from;
		float past = dot(towards, way);
		if (!business && past < away) {
			light = mix(vec3(1.7), light, smoothstep(0.13, 0.17, length(towards - way * past)));
		}
		day = surface * exp(-0.3 * hit.z);

		// Curtains at the sides, or a blind some way down, thin enough to glow.
		vec2 in_window = (at - window.xy) / window.zw;
		float cloth = 0.0;
		if (!business) {
			float drawn = pick.w < 0.12 ? 0.5 : pick.w < 0.7 ? 0.10 + 0.14 * look.w : 0.0;
			cloth = step(0.5 - abs(in_window.x), drawn);
			if (pick.w >= 0.7 && more.z < 0.6) {
				cloth = step(0.5 - 0.55 * more.z, in_window.y);
			}
		}
		if (cloth > 0.0) {
			vec3 weave = mix(vec3(0.62, 0.58, 0.50), more.x < 0.5 ? vec3(0.50, 0.34, 0.24) : vec3(0.34, 0.40, 0.42), step(0.6, more.y));
			float folds = 0.86 + 0.14 * sin(at.x * 38.0 + sin(at.x * 11.0) * 2.0);
			light = weave * folds * 0.55;
			day = weave * folds;
		}
		light = mix(mean_light, light, detail);
		day = mix(mean_day, day, detail);
	}
	day *= ROOM_DAYLIGHT;
	return light * lamp;
}

#endif
