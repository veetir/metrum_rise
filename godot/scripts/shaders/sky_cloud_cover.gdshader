shader_type sky;

#include "res://scripts/shaders/weather_clouds.gdshaderinc"
#include "res://scripts/shaders/night_sky.gdshaderinc"

uniform sampler2D sky_view : filter_linear, repeat_disable;
uniform float solar_slice;
uniform vec3 sky_gain;
uniform float sky_saturation;
uniform float haze;
uniform vec3 twilight;
// Share of the visible sky the radiance cubemap keeps.
uniform float radiance_scale = 1.0;
// The day cycle's authored cloud colours: the shaded body and the sunlit side.
uniform vec4 cloud_shadow_color : source_color = vec4(0.52, 0.58, 0.64, 1.0);
uniform vec4 cloud_light_color : source_color = vec4(0.88, 0.91, 0.94, 1.0);
uniform float sun_curve = 0.12;
// The weather's coverage as SceneLighting last applied it. A material parameter rather than the
// weather_clouds global, because only a material change refreshes the radiance cubemap.
uniform float cloud_cover = 0.45;
uniform vec4 deck_air; // Linear horizon radiance and closed fraction.
// The disks are placed explicitly rather than read from LIGHT0 so that disk brightness and
// key-light energy can disagree. A sun on the horizon has to stay visible long after it has
// stopped being a useful key light, and the moon is not a Godot light at all.
uniform vec3 sun_disk_direction = vec3(0.0, 1.0, 0.0);
uniform vec4 sun_disk_color : source_color = vec4(1.0, 0.97, 0.92, 1.0);
uniform float sun_disk_intensity = 1.45;
uniform float sun_disk_deg = 0.62;
uniform float sun_halo_deg = 7.5;
uniform float sun_halo_strength = 0.20;
uniform vec3 moon_disk_direction = vec3(0.0, -1.0, 0.0);
uniform vec4 moon_disk_color : source_color = vec4(0.92, 0.94, 1.0, 1.0);
uniform float moon_disk_intensity = 0.0;
uniform float moon_disk_deg = 0.62;
uniform float moon_halo_deg = 3.2;
uniform float moon_halo_strength = 0.06;
// Share of the night side the earth lights faintly: earthshine.
const float MOON_EARTHSHINE = 0.015;
// Fades a disk out as it passes below the dome's horizon. It starts below zero so a setting
// sun survives all the way down to the horizon line instead of vanishing several degrees up.
uniform float sun_horizon_fade_start = -0.060;
uniform float sun_horizon_fade_end = -0.010;

vec3 atmosphere(vec3 eye) {
	// Mirror about the solar meridian. The table samples squared vertical cosine.
	vec2 horizontal = eye.xz / max(length(eye.xz), 0.00001);
	float az = acos(clamp(dot(horizontal, normalize(sun_disk_direction.xz)), -1.0, 1.0));
	vec2 uv = vec2(az / PI, sqrt(max(eye.y, 0.0)));
	vec2 size = vec2(textureSize(sky_view, 0));
	// Half-texel inset keeps bilinear filtering within a 32 x 24 slice.
	vec2 pixel = uv * vec2(size.x - 1.0, 23.0) + 0.5;
	pixel.y += 24.0 * floor(solar_slice);
	vec3 lower = texture(sky_view, pixel / size).rgb;
	vec3 upper = texture(sky_view, (pixel + vec2(0.0, 24.0)) / size).rgb;
	vec3 light = mix(lower, upper, fract(solar_slice)) * sky_gain;
	float grey = dot(light, vec3(0.2126, 0.7152, 0.0722));
	vec3 sky_light = max(mix(vec3(grey), light, sky_saturation), light * 0.2);
	vec3 sky = sky_light + twilight * (1.0 - 0.55 * uv.y);
	if (haze == 0.0) {
		return sky * (1.0 + min(eye.y, 0.0) * 0.65);
	}
	// The longer path at grazing angles reddens the solar aureole. Keep
	// violet diffuse light off axis and the atlas blue at the zenith.
	float forward = max(dot(eye, sun_disk_direction), 0.0);
	float sunset = 1.0 - smoothstep(0.035, 0.125, sun_disk_direction.y);
	// At sunset the colour belongs to the sun: the band is tall below it, thin and faint across
	// the sky from it, and leaves the atlas blue above both.
	float toward = pow(forward, 4.0);
	float belt = haze * (1.0 - smoothstep(0.0, mix(0.24, mix(0.13, 0.34, toward), sunset), eye.y));
	belt *= mix(1.0, mix(0.40, 1.0, toward), sunset);
	float core = smoothstep(0.982, 1.0, forward);
	float reach = forward * forward * (1.0 - smoothstep(0.02, 0.22, eye.y));
	vec3 scatter = mix(mix(vec3(0.25, 0.038, 0.13), vec3(0.34, 0.17, 0.17), sunset),
		mix(vec3(1.35, 0.085, 0.009), vec3(1.35, 0.23, 0.035), sunset), reach);
	scatter += vec3(3.2, 0.83, 0.08) * core * core;
	// Keep the narrow aureole distinct from the darker copper sky around it.
	vec3 extinction = mix(vec3(0.72, 0.83, 1.0), mix(vec3(1.05, 1.15, 1.15), vec3(0.95, 1.40, 1.55), toward), sunset);
	sky = sky * max(vec3(0.025), 1.0 - belt * extinction) + scatter * belt;
	return sky * (1.0 + min(eye.y, 0.0) * 0.65);
}

vec3 add_disk(
	vec3 color,
	vec3 eye,
	vec3 body_direction,
	vec3 tint,
	float intensity,
	float diameter_deg,
	float halo_deg,
	float halo_strength,
	vec3 lit_from
) {
	if (intensity <= 0.0) {
		return color;
	}
	vec3 body = normalize(body_direction);
	float angle = acos(clamp(dot(body, eye), -1.0, 1.0));
	float radius = max(radians(diameter_deg) * 0.5, 0.0001);
	float disk = 1.0 - smoothstep(radius * 0.82, radius * 1.18, angle);
	// A body lit from `lit_from` shows its phase: the near hemisphere's normal under this pixel,
	// shaded by the light with a soft terminator; the halo follows the lit fraction. A zero
	// `lit_from` is a self-lit body.
	if (dot(lit_from, lit_from) > 0.0 && disk > 0.0) {
		vec3 across = (eye - body * dot(eye, body)) / sin(radius);
		vec3 normal = across - body * sqrt(max(1.0 - dot(across, across), 0.0));
		float lit = smoothstep(-0.08, 0.08, dot(normal, lit_from));
		float illumination = 0.5 * (1.0 - dot(body, lit_from));
		disk *= mix(MOON_EARTHSHINE, 1.0, lit);
		halo_strength *= illumination * illumination;
	}
	float halo_range = radians(max(halo_deg, 0.01));
	float halo_base = clamp(1.0 - angle / halo_range, 0.0, 1.0);
	float halo = pow(halo_base, 1.0 / max(sun_curve, 0.02));
	// Masked by the sample direction, not by the body's own elevation, so a body sitting on
	// the horizon keeps the half of its disk that is still above the line.
	float horizon_mask = smoothstep(sun_horizon_fade_start, sun_horizon_fade_end, eye.y);
	return color + tint * intensity * (disk * 1.25 + halo * halo_strength) * horizon_mask;
}

// The visible clouds are laid over the sky by weather_cloud_effect.gd. Radiance sees the deck
// only as its mean cover. It reads no texture and no drift, so moving clouds never dirty the
// radiance map; it changes only with the gated palette and coverage (`cloud_cover`).
vec4 cloud_mean_cover(vec3 eye) {
	float above = smoothstep(0.02, 0.25, eye.y);
	float coverage = cloud_cover;
	vec3 colour = mix(cloud_shadow_color.rgb, cloud_light_color.rgb, 0.45);
	return vec4(colour, coverage * mix(0.35, 0.85, coverage) * above);
}

void sky() {
	vec3 base_color = atmosphere(EYEDIR);
	if (!AT_CUBEMAP_PASS) {
		base_color += night_sky(EYEDIR, length(fwidth(EYEDIR)));
	}
	base_color = add_disk(
		base_color,
		EYEDIR,
		sun_disk_direction,
		sun_disk_color.rgb,
		sun_disk_intensity,
		sun_disk_deg,
		sun_halo_deg,
		sun_halo_strength,
		vec3(0.0)
	);
	base_color = add_disk(
		base_color,
		EYEDIR,
		moon_disk_direction,
		moon_disk_color.rgb,
		moon_disk_intensity,
		moon_disk_deg,
		moon_halo_deg,
		moon_halo_strength,
		normalize(sun_disk_direction)
	);
	if (AT_CUBEMAP_PASS) {
		vec4 clouds = cloud_mean_cover(EYEDIR);
		base_color = mix(base_color, clouds.rgb, clouds.a) * radiance_scale;
	}
	// The compositor loses optical depth at grazing angles. Keep the
	// same diffuse air behind the horizon, including in the water sky.
	COLOR = mix(base_color, deck_air.rgb * (AT_CUBEMAP_PASS ? radiance_scale : 1.0),
		deck_air.w * (1.0 - smoothstep(0.0, 0.16, EYEDIR.y)));
}
