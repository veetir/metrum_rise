# SPDX-License-Identifier: GPL-3.0-or-later

## The e-scooter: its top speed, what kerbs and walls do to it, that its wheels turn as far as it goes,
## and the hands and feet of every figure on the bars and the deck.
extends SceneTree

const Scooter := preload("res://scripts/tools/scooter.gd")
const DriveObstacles := preload("res://scripts/tools/drive_obstacles.gd")
const WalkerBody := preload("res://scripts/tools/walker_body.gd")
const WalkerFigure := preload("res://scripts/tools/walker_figure.gd")

var _failed := 0


class Ground:
	extends Node
	# The height by how far north (-z), and what it is.
	var height := func(_ahead: float) -> float: return 0.0
	var kind := "road"

	func get_surface_below(at: Vector2, _from_y: float) -> float:
		return height.call(-at.y)

	func get_camera_water_surface_at(_at: Vector2) -> float:
		return NAN

	func get_terrain_world_size() -> Vector2:
		return Vector2(4000.0, 4000.0)

	func get_drive_ground(_at: Vector3) -> String:
		return kind


class Open:
	extends DriveObstacles

	func see_cars(_at: Vector3, _delta: float) -> void:
		pass

	func follow(_at: Vector2, _velocity: Vector2, _near_ground := true) -> void:
		pass

	func hit(_at: Vector2, _radius: float, _y: float) -> Dictionary:
		return {}


func _init() -> void:
	_run.call_deferred()


func _run() -> void:
	var ground := Ground.new()
	root.add_child(ground)
	var scooter := Scooter.new(ground, Open.new())
	root.add_child(scooter)

	scooter.begin(Vector3.ZERO, 0.0)
	var fastest := 0.0
	var turned := 0.0
	for i in 600:
		var before := scooter.rolled
		scooter.advance(1.0 / 30.0, 1.0, 0.0)
		turned += fposmod(scooter.rolled - before, TAU)
		fastest = maxf(fastest, scooter.speed)
	_expect(fastest <= 25.0 / 3.6 + 0.001 and fastest > 6.8, "25 km/h and no more: %.2f" % fastest)
	_expect(absf(turned * Scooter.WHEEL_M + scooter.at.z) < 0.02 * -scooter.at.z, "the wheels turn as far as it goes")
	for i in 300:
		scooter.advance(1.0 / 30.0, 0.0, 0.0)
	_expect(scooter.speed == 0.0, "it rolls to a stop")

	scooter.begin(Vector3.ZERO, 0.0)
	for i in 300:
		scooter.advance(1.0 / 30.0, 1.0, 0.0, 0.0, false, true)
	_expect(scooter.speed > 40.0 / 3.6, "the boost takes it over 40 km/h: %.1f" % (scooter.speed * 3.6))
	for i in 60:
		scooter.advance(1.0 / 30.0, 1.0, 0.0)
	_expect(scooter.speed < 25.0 / 3.6 + 0.3, "and let go it is back at 25")

	scooter.begin(Vector3.ZERO, 0.0)
	for i in 150:
		scooter.advance(1.0 / 30.0, 1.0, 0.0)
	var most_out := 0.0
	for i in 30:
		scooter.advance(1.0 / 30.0, 0.0, 1.0, 0.0, true)
		most_out = maxf(most_out, scooter.slide)
	_expect(absf(scooter.heading) > 2.2, "a second of handbrake turns it round: %.2f" % scooter.heading)
	_expect(most_out > 0.6, "the rear slides out: %.2f" % most_out)
	for i in 30:
		scooter.advance(1.0 / 30.0, 0.5, 0.0)
	_expect(scooter.slide < 0.02, "it grips again")

	scooter.begin(Vector3.ZERO, 0.0)
	for i in 60:
		scooter.advance(1.0 / 30.0, 0.0, 0.0, 1.0)
	_expect(scooter.weight > 0.95 and scooter._dips.x > 0.005 and scooter._dips.y < 0.0, "weight forward presses the front")

	var past := func(kerb: float) -> Vector2:
		ground.height = func(ahead: float) -> float: return kerb if ahead > 20.0 else 0.0
		scooter.begin(Vector3.ZERO, 0.0)
		var slowest := INF
		for i in 300:
			scooter.advance(1.0 / 30.0, 1.0, 0.0)
			if scooter.at.z < -17.0:
				slowest = minf(slowest, scooter.speed)
		return Vector2(slowest, -scooter.at.z)
	var lowered: Vector2 = past.call(0.03)
	var full: Vector2 = past.call(0.12)
	var wall: Vector2 = past.call(0.4)
	_expect(lowered.x > 6.5, "a lowered kerb costs nothing: %.2f" % lowered.x)
	_expect(full.x < 3.5 and full.y > 25.0, "a full one costs most of its pace, and it gets over: %s" % full)
	_expect(wall.y < 20.0, "a wall stops it: %s" % wall)

	ground.height = func(ahead: float) -> float: return ahead * 0.1
	scooter.begin(Vector3.ZERO, 0.0)
	for i in 300:
		scooter.advance(1.0 / 30.0, 1.0, 0.0)
	_expect(scooter.speed < 5.6 and scooter.speed > 3.0, "slower uphill: %.2f" % scooter.speed)
	ground.height = func(_ahead: float) -> float: return 0.0
	ground.kind = "beach"
	scooter.begin(Vector3.ZERO, 0.0)
	for i in 200:
		scooter.advance(1.0 / 30.0, 1.0, 0.0)
	_expect(scooter.speed < 2.1, "clearly slower on sand")
	ground.kind = "road"

	for who in WalkerBody.PEOPLE:
		var figure := WalkerFigure.new(who["figure"])
		root.add_child(figure)
		var skeleton: Skeleton3D = figure.find_children("*", "Skeleton3D", true, false)[0]
		for way: Vector2 in [Vector2.ZERO, Vector2(1, 0), Vector2(-1, 0), Vector2(0, 1), Vector2(0, -1)]:
			var turn := way.x
			scooter.begin(Vector3.ZERO, 0.0)
			for i in 40:
				scooter.advance(1.0 / 30.0, 0.15, turn, way.y)
			scooter.seat(figure)
			var bars: Transform3D = scooter._steer.global_transform
			for side: String in ["L", "R"]:
				var hand := skeleton.global_transform * skeleton.get_bone_global_pose(skeleton.find_bone("hand_" + side)).origin
				var held: Vector3 = bars * WalkerFigure.RIDE_HANDS[side].origin
				_expect(hand.distance_to(held) < 0.02, "%s holds the bars, %.0f: %.3f" % [who["figure"], turn, hand.distance_to(held)])
				var foot := skeleton.get_bone_global_pose(skeleton.find_bone("foot_" + side)).origin
				_expect(absf(foot.x - WalkerFigure.RIDE_FEET[side].origin.x) < 0.02 and foot.y < 0.27, "%s stands on the deck" % who["figure"])
		figure.free()
	scooter.park()
	_expect(not scooter.is_ridden and scooter.visible, "it stays on its stand")
	print("scooter_test: ", "OK" if _failed == 0 else "%d FAILED" % _failed)
	quit(1 if _failed else 0)


func _expect(is_true: bool, what: String) -> void:
	if not is_true:
		_failed += 1
		push_error("scooter_test: " + what)
