# SPDX-License-Identifier: GPL-3.0-or-later

## The medical helicopter while nobody plays it (docs/vehicles.md "Flights of their own"): it stands
## on the hospital's pad, now and then flies to a home, waits there and flies back. A view only: the
## city's simulation knows nothing of it. It leaves the sky to a player who flies.
##
## Rust methods called: get_nearest_hospital(), get_delivery_places()
extends Node3D

const DriveMode := preload("res://scripts/tools/drive_mode.gd")
const DriveObstacles := preload("res://scripts/tools/drive_obstacles.gd")
const HelicopterBody := preload("res://scripts/tools/helicopter_body.gd")
const HelicopterPilot := preload("res://scripts/tools/helicopter_pilot.gd")
const MedicalFlight := preload("res://scripts/tools/medical_flight.gd")

enum Leg { NONE, RESTING, LOOKING, OUT, WAITING, BACK }

## Seconds of the city's time between two flights, and on the ground at a home.
const REST_S := Vector2(100.0, 240.0)
const FIRST_REST_S := Vector2(20.0, 50.0)
const WAIT_S := Vector2(18.0, 32.0)
# How often a city without a pad is asked again, and one with a pad whether it still stands.
const ASK_S := 5.0
const HOMES_M := 2500.0
const HOMES := 160
# It does not go back near the homes of its last flights while others are to be had.
const LAST_FLIGHTS := 4
const AWAY_M := 400.0
# It keeps up with a faster city only so far, in steps no longer than this.
const FASTEST := 3.0
const STEP_S := 1.0 / 30.0
# A flight that takes longer is given up.
const LONGEST_S := 240.0
const MEDICAL := 3

var simulation_node: Node
var drive_mode: DriveMode
## The city's speed, 0 while it is paused.
var city_speed := func() -> float: return 1.0

var leg := Leg.NONE
var body: HelicopterBody

var _obstacles: DriveObstacles
var _search: MedicalFlight
var _pilot: HelicopterPilot
var _hospital := {}
var _pad := Vector3.INF
var _been: Array[Vector3] = []
var _left := 0.0
var _until_asked := 0.0
var _since := 0.0


func _process(delta: float) -> void:
	step(delta)


## One frame.
func step(delta: float) -> void:
	if drive_mode != null and (drive_mode.wants_sky() or not drive_mode.input_manager.is_world_ready()):
		end()
		return
	_until_asked -= delta
	if _until_asked <= 0.0:
		_until_asked = ASK_S
		_ask_for_pad()
	if leg == Leg.NONE:
		return
	var time := delta * minf(city_speed.call(), FASTEST)
	if time <= 0.0:
		return
	if leg == Leg.LOOKING:
		_look()
	var steps := maxi(ceili(time / STEP_S - 0.01), 1)
	for i in steps:
		_advance(time / steps)


## Takes the helicopter away, as for another world; it is back on its pad when the city has one.
func end() -> void:
	if leg == Leg.NONE:
		return
	leg = Leg.NONE
	_until_asked = 0.0
	_search.stop_looking()
	body.visible = false


# Between flights only the pad's place matters; one that has gone takes the helicopter with it.
func _ask_for_pad() -> void:
	var near := _pad if _pad.is_finite() else Vector3.ZERO
	var hospital: Variant = simulation_node.get_nearest_hospital(near)
	if not hospital is Dictionary:
		return
	var pads: PackedVector3Array = hospital.get("pads", PackedVector3Array())
	if pads.is_empty():
		end()
		return
	_hospital = hospital
	if leg != Leg.NONE and pads[0].distance_to(_pad) < 1.0:
		return
	_pad = pads[0]
	_stand_on_pad(FIRST_REST_S)


func _stand_on_pad(rest: Vector2) -> void:
	if body == null:
		_obstacles = DriveObstacles.new()
		body = HelicopterBody.new(simulation_node, _obstacles)
		add_child(body)
		body.wear(MEDICAL)
		body.draw_far_levels()
		_search = MedicalFlight.new()
		_search.simulation_node = simulation_node
		_search.obstacles = _obstacles
		_search.machine = body
		add_child(_search)
	_search.stop_looking()
	_obstacles.begin(simulation_node, get_tree(), Vector2(_pad.x, _pad.z))
	body.stand(_pad, 0.0)
	body.running = false
	body.seat_pilot(false)
	body.visible = true
	leg = Leg.RESTING
	_left = randf_range(rest.x, rest.y)


func _advance(delta: float) -> void:
	match leg:
		Leg.RESTING:
			if body.rotor > 0.0:
				body.idle(delta)
			_left -= delta
			if _left <= 0.0:
				_begin_looking()
		Leg.LOOKING:
			if body.rotor > 0.0:
				body.idle(delta)
		Leg.OUT, Leg.BACK:
			_since += delta
			body.advance(delta, _pilot.command(body))
			if _pilot.has_landed(body):
				_arrive()
			elif _since > LONGEST_S:
				_stand_on_pad(REST_S)
		Leg.WAITING:
			body.advance(delta, HelicopterBody.Command.new())
			_left -= delta
			if _left <= 0.0:
				_fly(Leg.BACK, _pad)


func _begin_looking() -> void:
	var places: Variant = simulation_node.get_delivery_places(_pad, HOMES_M, HOMES)
	if not places is Array:
		return
	var homes: Array = places.filter(func(place: Dictionary) -> bool: return place["zone"] == "residential")
	if homes.is_empty():
		_left = randf_range(REST_S.x, REST_S.y)
		return
	var elsewhere := homes.filter(func(home: Dictionary) -> bool:
		return _been.all(func(spot: Vector3) -> bool: return spot.distance_to(home["stop"]) > AWAY_M))
	if not elsewhere.is_empty():
		homes = elsewhere
	# The city may have been built on since the last flight.
	_obstacles.begin(simulation_node, get_tree(), Vector2(_pad.x, _pad.z))
	_search.look_for_calls(homes, _hospital)
	leg = Leg.LOOKING


func _look() -> void:
	var found := _search.look()
	if not found.is_empty():
		_search.stop_looking()
		body.running = true
		body.seat_pilot(true)
		_been.append(found["spot"])
		if _been.size() > LAST_FLIGHTS:
			_been.pop_front()
		_fly(Leg.OUT, found["spot"])
	elif not _search.is_looking():
		leg = Leg.RESTING
		_left = randf_range(REST_S.x, REST_S.y)


func _fly(way: Leg, to: Vector3) -> void:
	leg = way
	_since = 0.0
	_pilot = HelicopterPilot.new(to)


func _arrive() -> void:
	if leg == Leg.OUT:
		leg = Leg.WAITING
		_left = randf_range(WAIT_S.x, WAIT_S.y)
		return
	leg = Leg.RESTING
	body.running = false
	body.seat_pilot(false)
	_left = randf_range(REST_S.x, REST_S.y)
