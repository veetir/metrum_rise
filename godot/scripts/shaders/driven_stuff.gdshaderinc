// SPDX-License-Identifier: GPL-3.0-or-later
// What the driven close-up is made of. The third id byte of each face (tools/driven_closeup.py,
// STUFF) names it. The points are the model's own in metres, before wheels turn or springs move,
// so the grain stays on the car. Detail finer than a pixel fades out.

const int STUFF_RUBBER = 1;
const int STUFF_METAL = 2;
const int STUFF_PAINT = 3;
const int STUFF_PLASTIC = 4;
const int STUFF_CLOTH = 5;
const int STUFF_LENS = 6;
const int STUFF_REFLECTOR = 7;
const int STUFF_SKIN = 8;

float stuff_hash(vec3 p) {
	p = fract(p * 0.1031);
	p += dot(p, p.zyx + 31.32);
	return fract((p.x + p.y) * p.z);
}

float stuff_noise(vec3 p) {
	vec3 i = floor(p);
	vec3 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	vec4 low = vec4(stuff_hash(i), stuff_hash(i + vec3(1.0, 0.0, 0.0)), stuff_hash(i + vec3(0.0, 1.0, 0.0)),
		stuff_hash(i + vec3(1.0, 1.0, 0.0)));
	vec4 high = vec4(stuff_hash(i + vec3(0.0, 0.0, 1.0)), stuff_hash(i + vec3(1.0, 0.0, 1.0)),
		stuff_hash(i + vec3(0.0, 1.0, 1.0)), stuff_hash(i + vec3(1.0, 1.0, 1.0)));
	vec4 z = mix(low, high, f.z);
	vec2 y = mix(z.xz, z.yw, f.x);
	return mix(y.x, y.y, f.y);
}

// 1 while a pattern `size` metres across is drawn over at least two pixels, 0 under one.
float stuff_seen(float size, float pixel) {
	return smoothstep(1.0, 2.5, size / max(pixel, 1e-6));
}

// `normal` bent by a height in metres that varies over the surface.
vec3 stuff_bend(vec3 normal, vec3 view, float height) {
	vec3 dx = dFdx(view);
	vec3 dy = dFdy(view);
	vec3 a = cross(dy, normal);
	vec3 b = cross(normal, dx);
	float area = dot(dx, a);
	vec3 slope = sign(area) * (dFdx(height) * a + dFdy(height) * b);
	return normalize(max(abs(area), 1e-12) * normal - slope);
}

void stuff_surface(int kind, vec3 p, vec3 n, vec3 w, vec3 view, inout vec3 albedo, inout float roughness,
		inout float metallic, inout float ao, inout vec3 normal) {
	float pixel = max(length(dFdx(view)), length(dFdy(view)));
	float broad = stuff_noise(p * 3.1);
	float mid = stuff_noise(p * 17.0);
	// Road dirt: thrown up from below, more behind the wheels than elsewhere.
	float dirt = smoothstep(1.05, 0.30, p.y + 0.45 * (broad - 0.5)) * (0.55 + 0.45 * mid);
	const vec3 DUST = vec3(0.17, 0.145, 0.115);
	float height = 0.0;
	if (kind == STUFF_RUBBER) {
		float r = length(w.yz);
		float across = abs(w.x);
		float turn = atan(w.y, w.z);
		float tread = smoothstep(0.335, 0.342, r);
		// Blocks between slanted cuts, staggered from rib to rib.
		float rib = floor(across / 0.036);
		float cut = abs(fract(turn * 60.0 / TAU + 0.5 * rib + across * 9.0) - 0.5);
		float groove = 1.0 - smoothstep(0.05, 0.11, cut);
		groove *= tread * stuff_seen(0.009, pixel);
		// The wall: rings by the bead and the shoulder, and a band of raised marks between them.
		float wall = 1.0 - tread;
		float rings = smoothstep(0.6, 1.0, cos((r - 0.24) * TAU / 0.021)) * (1.0 - smoothstep(0.004, 0.02, min(abs(r - 0.243), abs(r - 0.318))));
		float marks = step(0.45, stuff_hash(vec3(floor(turn * 90.0 / TAU), 3.0, 7.0))) * step(0.28, fract(turn * 90.0 / TAU))
			* step(0.272, r) * step(r, 0.292) * step(0.35, fract(turn * 3.0 / TAU + 0.1));
		height = -0.004 * groove + wall * stuff_seen(0.006, pixel) * (0.0012 * rings + 0.0007 * marks);
		albedo = mix(vec3(0.030, 0.030, 0.031), vec3(0.052, 0.050, 0.047), mid);
		albedo *= 1.0 - 0.65 * groove;
		albedo += wall * 0.012 * marks * stuff_seen(0.006, pixel);
		float dusty = mix(0.14 + 0.32 * broad, 0.30, tread) * (0.6 + 0.4 * mid);
		albedo = mix(albedo, DUST, dusty * (1.0 - groove));
		roughness = 0.80 + 0.14 * mid;
		ao *= 1.0 - 0.5 * groove;
	} else if (kind == STUFF_METAL) {
		// Drawn along the car, or round the wheel.
		float r = length(w.yz);
		bool on_wheel = r > 0.0001;
		vec3 along = on_wheel ? vec3(r * 900.0, atan(w.y, w.z) * 6.0, w.x * 60.0) : p * vec3(700.0, 700.0, 14.0);
		float streak = mix(0.5, stuff_noise(along), stuff_seen(0.0022, pixel));
		roughness = clamp(0.30 + 0.16 * streak + 0.14 * mid, 0.05, 1.0);
		albedo *= 0.80 + 0.14 * streak + 0.10 * broad;
		height = 0.00006 * streak;
		if (on_wheel) {
			// Brake dust gathers in the hollows.
			float dust = clamp(0.20 + 0.55 * smoothstep(0.112, 0.062, abs(w.x)) + 0.25 * (broad - 0.5), 0.0, 0.85);
			albedo = mix(albedo, vec3(0.055, 0.048, 0.042), dust);
			metallic *= 1.0 - 0.75 * dust;
			roughness = mix(roughness, 0.85, dust);
		}
	} else if (kind == STUFF_PAINT) {
		// The sheet is not dead flat, and lacquer has a fine skin.
		height = 0.0009 * stuff_noise(p * 2.3) + 0.000010 * stuff_noise(p * 420.0) * stuff_seen(0.0024, pixel);
		albedo *= 0.94 + 0.10 * broad;
		float film = 0.62 * dirt * smoothstep(0.95, 0.35, p.y) + 0.05 * mid;
		albedo = mix(albedo, DUST, film);
		roughness = mix(roughness - 0.06 + 0.10 * mid, 0.82, clamp(film * 1.3, 0.0, 1.0));
	} else if (kind == STUFF_PLASTIC) {
		float grain = stuff_noise(p * 620.0) * stuff_seen(0.0016, pixel);
		height = 0.00016 * grain;
		// Black trim greys in the sun.
		albedo = albedo * (0.9 + 0.35 * broad) + 0.010 * max(n.y, 0.0);
		albedo = mix(albedo, DUST, 0.45 * dirt);
		roughness = 0.58 + 0.18 * mid + 0.12 * dirt;
	} else if (kind == STUFF_CLOTH) {
		vec3 thread = p * 420.0;
		float weave = (sin(thread.x + thread.y) * sin(thread.z - thread.y)) * stuff_seen(0.012, pixel);
		height = 0.00025 * weave;
		albedo *= 0.82 + 0.30 * broad + 0.12 * (mid - 0.5) + 0.10 * weave;
		roughness = 0.92;
	} else if (kind == STUFF_LENS) {
		// Moulded flutes, with a darker square grid behind them.
		float flutes = cos(p.x * TAU / 0.014);
		float rows = cos(p.y * TAU / 0.024);
		float seen = stuff_seen(0.010, pixel);
		height = seen * (0.0009 * flutes + 0.0006 * rows);
		albedo *= mix(0.72, 0.50 + 0.30 * smoothstep(-0.9, 0.2, flutes) * smoothstep(-0.95, 0.0, rows) + 0.14 * flutes, seen);
		roughness = 0.12;
	} else if (kind == STUFF_REFLECTOR) {
		// Facets of a pressed reflector, a shade each.
		float facet = stuff_hash(vec3(floor(p.x / 0.016), floor(p.y / 0.016), 5.0));
		albedo *= mix(0.88, 0.70 + 0.36 * facet, stuff_seen(0.016, pixel));
		roughness = 0.22;
	} else if (kind == STUFF_SKIN) {
		albedo *= 0.92 + 0.14 * mid;
		roughness = 0.62;
	}
	normal = stuff_bend(normal, view, height);
}
