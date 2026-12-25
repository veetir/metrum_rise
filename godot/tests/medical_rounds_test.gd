# SPDX-License-Identifier: GPL-3.0-or-later

## The medical helicopter that nobody plays (docs/vehicles.md "Flights of their own"): it rests on
## its pad, flies to a home and back, stops with the city, and is gone without a hospital.
extends SceneTree

const Rounds := preload("res://scripts/tools/medical_rounds.gd")
const PAD := Vector3(0.0, 27.0, 0.0)
const HOME := Vector3(420.0, 0.0, -260.0)
const STEP := 1.0 / 60.0

var failures := 0


class City extends Node:
	var pads := PackedVector3Array([PAD, PAD + Vector3(9.0, 0.0, 0.0)])
	# A tower with the pad on top.
	func get_world_surface_height(at: Vector2) -> float: return PAD.y if at.length() < 14.0 else 0.0
	func get_surface_below(at: Vector2, from_y: float) -> float:
		var top := get_world_surface_height(at)
		return top if top <= from_y else NAN
	func get_camera_water_surface_at(_at: Vector2) -> float: return NAN
	func get_terrain_world_size() -> Vector2: return Vector2(4000.0, 4000.0)
	func get_drive_ground(_at: Vector3) -> String: return "meadow"
	func get_taxi_route(_from: Vector3, _to: Vector3) -> Variant: return {}
	func get_nearest_hospital(_near: Vector3) -> Variant:
		return {} if pads.is_empty() else {"stop": PAD, "pads": pads}
	func get_delivery_places(_near: Vector3, _radius: float, _most: int) -> Variant:
		return [{"zone": "commercial", "stop": Vector3.ZERO, "way": PackedVector3Array([Vector3.ZERO])},
			{"zone": "residential", "stop": HOME, "way": PackedVector3Array([HOME, HOME])}]


func _initialize() -> void:
	call_deferred("_run")


func expect(value: bool, message: String) -> void:
	if not value:
		failures += 1
		push_error(message)


func _run() -> void:
	seed(7)
	var city := City.new()
	root.add_child(city)
	var rounds := Rounds.new()
	rounds.simulation_node = city
	var speed := [1.0]
	rounds.city_speed = func() -> float: return speed[0]
	root.add_child(rounds)
	rounds.set_process(false)
	rounds.step(STEP)
	expect(rounds.leg == Rounds.Leg.RESTING and rounds.body.visible, "it stands on the hospital from the start")
	expect(rounds.body.at.distance_to(PAD) < 0.2, "on its pad (%s)" % rounds.body.at)

	var took := _until(rounds, Rounds.Leg.OUT, 80.0)
	expect(took > 15.0, "it rests first (%.0f s)" % took)
	for i in 300:
		rounds.step(STEP)
	speed[0] = 0.0
	var held: Vector3 = rounds.body.at
	for i in 60:
		rounds.step(STEP)
	expect(held.distance_to(PAD) > 1.0 and rounds.body.at == held, "it stops in the air with a paused city")
	speed[0] = 1.0
	var out := _until(rounds, Rounds.Leg.WAITING, 90.0)
	var gap := Vector2(rounds.body.at.x - HOME.x, rounds.body.at.z - HOME.z).length()
	expect(out < 60.0 and gap < 40.0 and rounds.body.on_ground, "it lands near the home (%.0f s, %.0f m off)" % [out, gap])
	var waited := _until(rounds, Rounds.Leg.BACK, 60.0)
	expect(waited > 15.0, "it waits for the patient (%.0f s)" % waited)
	var back := _until(rounds, Rounds.Leg.RESTING, 90.0)
	expect(back < 60.0 and rounds.body.at.distance_to(PAD) < 5.0, "and comes back to the pad (%.0f s, %s)" % [back, rounds.body.at])
	print("flight: out %.0f s, back %.0f s, lands %.1f m from the pad's middle" % [out, back, rounds.body.at.distance_to(PAD)])

	city.pads = PackedVector3Array()
	for i in 400:
		rounds.step(STEP)
	expect(rounds.leg == Rounds.Leg.NONE and not rounds.body.visible, "without the hospital it is gone")
	rounds.free()
	print("medical_rounds_test: %s" % ("PASS" if failures == 0 else "FAIL"))
	quit(1 if failures > 0 else 0)


# Runs until `leg`; the seconds it took.
func _until(rounds: Rounds, leg: Rounds.Leg, most: float) -> float:
	var seconds := 0.0
	while rounds.leg != leg and seconds < most:
		rounds.step(STEP)
		seconds += STEP
	return seconds
