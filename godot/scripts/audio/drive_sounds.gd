# SPDX-License-Identifier: GPL-3.0-or-later

## The driven vehicle's sound (docs/sound.md "The driven vehicle"): engine, tyres, wind, knocks, and
## the echo of what stands beside the road.
##
## The engine is a set of loops recorded at fixed revs, under power and rolling, named by the revs
## (`world.drive.car_on.3300`). The two nearest the gearbox's revs play together, bent to them. All
## of it runs through its own bus, whose delays and reverb follow the walls and trees that
## drive_obstacles.gd finds round the car.
extends Node

const DriveGears := preload("res://scripts/tools/drive_gears.gd")
const DriveObstacles := preload("res://scripts/tools/drive_obstacles.gd")

const PREFIX := "world.drive."
const BEDS: Array[String] = ["screech", "scrub", "dirt", "grass", "forest", "roll", "wind", "scrape",
	"turbo"]
const BUS := "Drive"
# How fast a level follows its target, 1/s, and the level that counts as silence.
const LEVEL_RATE := 14.0
const SILENT := 0.002
const PITCH_BOUNDS := Vector2(0.4, 2.2)
# Echoes: rays round the car, how many are cast a frame and how far a wall is heard.
const RAYS := 24
const RAYS_A_FRAME := 4
const ECHO_M := DriveObstacles.WALLS_AHEAD_M
# The echo's level beside a wall, and how it falls with the distance: 1 is evenly.
const ECHO_LEVEL := 0.7
const ECHO_FALL := 1.3
const GROUND_INTERVAL_S := 0.12
# Milliseconds to a wall's echo on the left and the right; unequal, so they don't merge.
const LEFT_ECHO_MS := 68.0
const RIGHT_ECHO_MS := 109.0
# What a ground off the road sounds like, by its biome's name; any other is dirt.
const GROUND_BEDS: Dictionary[String, String] = {
	"meadow": "grass", "mesic_forest": "forest", "herb_rich_forest": "forest",
	"dry_heath_forest": "forest", "rocky_forest": "forest"}
# The turbo lets its pressure out loudest when the driver lifts, and only a little at a gear change.
const SHIFT_BLOW := 0.45
const BLOW_FROM := 0.4
# The knock from which a hit is a crash, m/s into the wall.
const CRASH_MPS := 6.0
# A fence is heard again only after the car has been off it this long.
const FENCE_REST_S := 0.5

# One loop and the level it is moving to.
class Loop:
	var player: AudioStreamPlayer
	var base_db := 0.0
	var gain := 0.0
	var target := 0.0
	var rpm := 0.0

var _sound: Node
var _beds: Dictionary[String, Loop] = {}
# By kind ("car_on"), sorted by revs.
var _engines: Dictionary[String, Array] = {}
var _delay: AudioEffectDelay
var _reverb: AudioEffectReverb
var _running := false
var _boost := 0.0
# The boost while the engine last pulled, 0 once it is let out.
var _held_boost := 0.0
var _scrape := 0.0
var _fence_rest := 0.0
var _ray := 0
var _walls := PackedFloat32Array()
var _ground_elapsed := 0.0
var _paved := true
var _ground := "dirt"
var _covered := false
var _open := Vector4.ZERO


func _ready() -> void:
	_sound = get_node_or_null("/root/Sound")
	if _sound == null:
		return
	_walls.resize(RAYS)
	_make_bus()
	_sound.bank_reloaded.connect(_on_bank_reloaded)
	_load()


func _exit_tree() -> void:
	for loop in _loops():
		loop.player.stop()
		loop.player.stream = null


## Starts the engine; the sounds fade in.
func begin() -> void:
	_running = _sound != null
	_boost = 0.0
	_held_boost = 0.0
	_scrape = 0.0
	_walls.fill(0.0)
	_ground_elapsed = GROUND_INTERVAL_S


## Switches the engine off; the sounds fade out by themselves.
func end() -> void:
	_running = false


func shifted(up: bool) -> void:
	_shot("shift")
	# The pressure let out as the throttle closes.
	if up and _boost > 0.55:
		_shot("blow_off", linear_to_db(_boost * SHIFT_BLOW))


## Something solid met at `into` m/s.
func hit(into: float) -> void:
	if into > CRASH_MPS:
		_shot("crash", linear_to_db(clampf(into / 20.0, 0.35, 1.0)))
	elif into > 0.8:
		_shot("bump", linear_to_db(clampf(into / CRASH_MPS, 0.2, 1.0)))


## A metal fence run into at `into` m/s: one jingle of the mesh, and a hard hit is a crash too.
func fence_hit(into: float) -> void:
	var leaning := _fence_rest > 0.0
	_fence_rest = FENCE_REST_S
	if leaning or into <= 0.8:
		return
	# Past the echo, which would repeat so sharp a sound.
	_shot("fence", linear_to_db(clampf(into / 12.0, 0.25, 1.0)), "World")
	if into > CRASH_MPS:
		_shot("crash", linear_to_db(clampf(into / 40.0, 0.15, 0.5)))


## Metal along a wall this frame, at `pace` m/s.
func scrape(pace: float) -> void:
	_scrape = clampf(pace / 15.0, 0.0, 1.0)


func sign_hit() -> void:
	_shot("sign")


## A hedge pushed into at `into` m/s.
func hedge_hit(into: float) -> void:
	if into > 0.8:
		_shot("hedge", linear_to_db(clampf(into / 10.0, 0.25, 1.0)))


## One frame of a drive. `car` is the drive mode.
func follow(delta: float, car: Node3D, gears: DriveGears, obstacles: DriveObstacles, truck: bool) -> void:
	if not _running:
		return
	var pace := absf(car.speed)
	_fence_rest = maxf(_fence_rest - delta, 0.0)
	_look_round(delta, car, obstacles)
	_boost = move_toward(_boost, gears.load * clampf((gears.rpm / gears.red_line - 0.3) / 0.4, 0.0, 1.0),
		delta * (1.4 if gears.load > 0.5 else 5.0))
	if gears.load > 0.7:
		_held_boost = _boost
	elif gears.load < 0.4:
		if _held_boost > BLOW_FROM and not gears.is_shifting() and not truck:
			_shot("blow_off", linear_to_db(_held_boost))
		_held_boost = 0.0
	_mix_engine(gears, "truck" if truck else "car")
	var skid: float = car.skid()
	var hard: float = smoothstep(0.75, 1.0, absf(car.yaw_rate) / car.MAX_TURN_RATE) * smoothstep(10.0, 20.0, pace)
	var braking: float = float(car._braking) * smoothstep(3.0, 14.0, pace)
	# Wheels spinning as the car sets off.
	var launch: float = gears.load * smoothstep(5.0, 1.0, pace) * float(gears.gear == 1 and pace > 0.3)
	var paved := 1.0 if _paved else 0.0
	_bed("screech", skid * paved, 0.86 + 0.2 * clampf(pace / 30.0, 0.0, 1.0))
	_bed("scrub", maxf(maxf(hard * 0.55, braking * 0.8), launch * 0.7) * (1.0 - skid * 0.6) * paved, 0.85 + pace / 90.0)
	var rough := (1.0 - paved) * clampf(pace / 14.0 + skid * 0.5, 0.0, 1.0)
	for name: String in ["dirt", "grass", "forest"]:
		# A slide tears up the soil under the grass and moss.
		_bed(name, rough * (1.0 if name == _ground else (0.5 * skid if name == "dirt" else 0.0)), 0.85 + pace / 80.0)
	_bed("roll", smoothstep(1.0, 35.0, pace) * paved, 0.75 + pace / 60.0)
	_bed("wind", pow(clampf(pace / 50.0, 0.0, 1.0), 1.6), 0.7 + pace / 80.0)
	_bed("scrape", _scrape, 0.8 + pace / 60.0)
	_bed("turbo", 0.0 if truck else _boost * _boost, 0.45 + 0.65 * gears.rpm / gears.red_line)
	_scrape = 0.0


func _process(delta: float) -> void:
	if _sound == null:
		return
	var blend := 1.0 - exp(-LEVEL_RATE * delta)
	for loop in _loops():
		loop.gain = lerpf(loop.gain, loop.target if _running else 0.0, blend)
		if loop.gain < SILENT and loop.target < SILENT or loop.gain < SILENT and not _running:
			if loop.player.playing:
				loop.player.stop()
			continue
		loop.player.volume_db = loop.base_db + linear_to_db(maxf(loop.gain, 0.0001))
		if not loop.player.playing and loop.player.stream != null:
			loop.player.play(randf() * loop.player.stream.get_length())


func _mix_engine(gears: DriveGears, kind: String) -> void:
	for name: String in _engines:
		for loop: Loop in _engines[name]:
			loop.target = 0.0
	# Louder as the revs rise.
	var level := lerpf(0.55, 1.0, gears.rpm / gears.red_line)
	_mix_revs(kind + "_on", gears.rpm, level * sin(gears.load * PI * 0.5))
	_mix_revs(kind + "_off", gears.rpm, level * cos(gears.load * PI * 0.5))


# The two loops round `rpm`, at equal power.
func _mix_revs(name: String, rpm: float, level: float) -> void:
	var loops: Array = _engines.get(name, [])
	for i in loops.size():
		var loop: Loop = loops[i]
		var share := 0.0
		if (i == 0 and rpm <= loop.rpm) or (i == loops.size() - 1 and rpm >= loop.rpm):
			share = 1.0
		elif i > 0 and rpm <= loop.rpm and rpm > loops[i - 1].rpm:
			share = inverse_lerp(loops[i - 1].rpm, loop.rpm, rpm)
		elif i < loops.size() - 1 and rpm > loop.rpm and rpm < loops[i + 1].rpm:
			share = 1.0 - inverse_lerp(loop.rpm, loops[i + 1].rpm, rpm)
		loop.target = level * sin(share * PI * 0.5)
		loop.player.pitch_scale = clampf(rpm / loop.rpm, PITCH_BOUNDS.x, PITCH_BOUNDS.y)


func _bed(name: String, level: float, pitch: float) -> void:
	var loop: Loop = _beds.get(name)
	if loop != null:
		loop.target = clampf(level, 0.0, 1.0)
		loop.player.pitch_scale = clampf(pitch, PITCH_BOUNDS.x, PITCH_BOUNDS.y)


func _shot(name: String, gain_db := 0.0, bus := BUS) -> void:
	if _running and _sound.bank.events.has(PREFIX + name):
		_sound.play(PREFIX + name, gain_db, bus)


# A few rays a frame to the walls round the car, the trees near it and what is overhead, turned into
# the echo: walls answer from their own side, trees with a short dull tail, a tunnel with a long one.
func _look_round(delta: float, car: Node3D, obstacles: DriveObstacles) -> void:
	var at := Vector2(car.car_position.x, car.car_position.z)
	for i in RAYS_A_FRAME:
		_ray = (_ray + 1) % RAYS
		var way := Vector2.from_angle(TAU * _ray / RAYS)
		_walls[_ray] = 1.0 - obstacles.wall_distance(at, way, ECHO_M) / ECHO_M
	_ground_elapsed += delta
	if _ground_elapsed >= GROUND_INTERVAL_S:
		_ground_elapsed = 0.0
		var simulation: Node = car.simulation_node
		_paved = simulation.get_hovered_edge(at.x, at.y) >= 0 or simulation.pick_building_at(at.x, at.y) != null
		if not _paved:
			_ground = GROUND_BEDS.get(simulation.get_biome_at(at.x, at.y).get("primary_name", ""), "dirt")
		_covered = simulation.get_world_surface_height(at) > car.car_position.y + car.STEP_UP_M
	var right := Vector2(cos(car.heading), -sin(car.heading))
	var left_wall := 0.0
	var right_wall := 0.0
	var walls := 0.0
	for i in RAYS:
		var side := Vector2.from_angle(TAU * i / RAYS).dot(right)
		walls += _walls[i] / RAYS
		if side > 0.4:
			right_wall = maxf(right_wall, _walls[i])
		elif side < -0.4:
			left_wall = maxf(left_wall, _walls[i])
	var trees := obstacles.trees_near(at)
	var now := Vector4(left_wall, right_wall, minf(walls * 2.0, 1.0), trees)
	if _covered:
		now = Vector4(1.0, 1.0, 1.0, 0.0)
	_open = _open.lerp(now, 1.0 - exp(-4.0 * delta))
	_delay.tap1_level_db = linear_to_db(0.0001 + ECHO_LEVEL * pow(_open.x, ECHO_FALL))
	_delay.tap2_level_db = linear_to_db(0.0001 + ECHO_LEVEL * pow(_open.y, ECHO_FALL))
	_reverb.wet = 0.03 + 0.36 * _open.z + 0.22 * _open.w + (0.18 if _covered else 0.0)
	_reverb.room_size = lerpf(0.35, 0.8, _open.z)
	_reverb.damping = lerpf(0.35, 0.85, _open.w / (_open.w + _open.z + 0.05))


func _loops() -> Array[Loop]:
	var all: Array[Loop] = []
	all.append_array(_beds.values())
	for name in _engines:
		all.append_array(_engines[name])
	return all


# The bus under World, so the World volume covers it.
func _make_bus() -> void:
	var index := AudioServer.get_bus_index(BUS)
	if index < 0:
		index = AudioServer.bus_count
		AudioServer.add_bus(index)
		AudioServer.set_bus_name(index, BUS)
		AudioServer.set_bus_send(index, "World")
	while AudioServer.get_bus_effect_count(index) > 0:
		AudioServer.remove_bus_effect(index, 0)
	_delay = AudioEffectDelay.new()
	_delay.dry = 1.0
	_delay.tap1_delay_ms = LEFT_ECHO_MS
	_delay.tap1_pan = -0.85
	_delay.tap1_level_db = -80.0
	_delay.tap2_delay_ms = RIGHT_ECHO_MS
	_delay.tap2_pan = 0.85
	_delay.tap2_level_db = -80.0
	_reverb = AudioEffectReverb.new()
	_reverb.dry = 1.0
	_reverb.wet = 0.0
	_reverb.hipass = 0.15
	_reverb.predelay_msec = 25.0
	_reverb.predelay_feedback = 0.0
	AudioServer.add_bus_effect(index, _delay)
	AudioServer.add_bus_effect(index, _reverb)


func _on_bank_reloaded(changed: PackedStringArray) -> void:
	for id in changed:
		if id.begins_with(PREFIX):
			_load()
			return


func _load() -> void:
	for loop in _loops():
		loop.player.queue_free()
	_beds.clear()
	_engines.clear()
	for id: String in _sound.bank.ids():
		if not id.begins_with(PREFIX) or not _sound.bank.events[id].settings.loop:
			continue
		var parts := id.trim_prefix(PREFIX).split(".")
		var loop := Loop.new()
		loop.player = AudioStreamPlayer.new()
		loop.player.stream = _sound.loop_stream(id)
		loop.player.bus = BUS
		loop.base_db = _sound.bank.events[id].settings.volume_db
		add_child(loop.player)
		if parts.size() == 2 and parts[1].is_valid_int():
			loop.rpm = float(parts[1])
			_engines.get_or_add(parts[0], []).append(loop)
		else:
			_beds[parts[0]] = loop
	for name in _engines:
		_engines[name].sort_custom(func(a: Loop, b: Loop) -> bool: return a.rpm < b.rpm)
	for name in BEDS:
		if not _beds.has(name):
			MetrumDebug.log("events", "sound: %s%s is missing, so the driven vehicle does without it" % [PREFIX, name])
