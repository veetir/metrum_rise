# SPDX-License-Identifier: GPL-3.0-or-later

## What the helicopter's emergency calls need of the ground (docs/vehicles.md "Medical flights"):
## which homes have somewhere to land within a short walk, and the way on foot between a door, the
## machine and the roof's door. DriveTaxi owns the job; this reads the city a little each frame.
##
## Rust methods called: get_taxi_route(), get_drive_ground(), get_surface_below()
extends Node3D

const DriveGround := preload("res://scripts/tools/drive_ground.gd")
const DriveObstacles := preload("res://scripts/tools/drive_obstacles.gd")
const FootWay := preload("res://scripts/tools/foot_way.gd")
const SkyMark := preload("res://scripts/tools/sky_mark.gd")

## People walk no further than this to the helicopter.
const WALK_M := 40.0
# A landing spot is looked for on circles this far from the door, at points so far apart.
const CIRCLES_M: Array[float] = [11.0, 16.0, 21.0, 26.0, 31.0, 36.0]
const SPOTS_M := 6.0
# Ways that fail before a door is given up.
const WAYS_AT_MOST := 5
const SEARCH_US := 1000
# With the machine landed the player waits for it.
const LANDED_SEARCH_US := 4000
# Once it has landed they go a longer way round, along a hedge to its gap.
const ROUND_M := 60.0
# Of the places given so many are asked about, the calls standing this far apart.
const ASKED := 12
const APART_M := 150.0
# How much a place that is hard to reach by road counts against one that is not.
const OFF_ROAD := 1.7
# In the machine's frame, its nose to -y: beside its doors, and what nobody walks through: the
# cabin, and the tail with its rotor.
const DOOR_M := Vector2(1.75, 0.3)
const CABIN := Rect2(-1.35, -3.2, 2.7, 6.0)
const TAIL := Rect2(-2.2, 2.4, 4.4, 7.0)

## The machine that is to land, a HelicopterBody.
var machine: Node3D
var simulation_node: Node
var obstacles: DriveObstacles
var mark: SkyMark

var _places: Array = []
var _hospital := {}
var _unpriced := 0
var _found: Array[Vector3] = []
# The spots left to try round the first place, once they are laid out.
var _spots := PackedVector3Array()
var _asked := false
var _spot := Vector3.ZERO
var _way: FootWay
var _ways := 0
# The ground known round whoever is waiting.
var _ground: FootWay


func _init() -> void:
	mark = SkyMark.new()
	add_child(mark)


# --- Where a call can come from --------------------------------------------------------------

## Begins to look for calls among `places` (get_delivery_places), first those that are far from
## `hospital` or hard to reach by road.
func look_for_calls(places: Array, hospital: Dictionary) -> void:
	_hospital = hospital
	_places = places
	for place: Dictionary in _places:
		place["weight"] = place["stop"].distance_to(hospital["stop"]) * randf_range(0.7, 1.3)
	_sort_places()
	_places = _places.slice(0, ASKED)
	_unpriced = _places.size()
	_found.clear()
	_asked = false
	_way = null


func stop_looking() -> void:
	_places = []
	_ground = null


func is_looking() -> bool:
	return not _places.is_empty()


## One step, once a frame; the place a call can come from when it found one, with its `spot`.
func look() -> Dictionary:
	if _places.is_empty():
		return {}
	if _unpriced > 0:
		_unpriced -= 1
		_weigh(_places[_unpriced])
		if _unpriced == 0:
			_sort_places()
		return {}
	var door: Vector3 = _places[0]["way"][0]
	if _way != null:
		if not _way.search(SEARCH_US):
			return {}
		var there := not _way.points.is_empty()
		_way = null
		if there:
			var place: Dictionary = _places[0]
			place["spot"] = _spot
			_found.append(door)
			_next_place()
			return place
		_ways += 1
		if _ways >= WAYS_AT_MOST:
			_next_place()
		return {}
	if _found.any(func(other: Vector3) -> bool: return other.distance_to(door) < APART_M):
		_next_place()
		return {}
	if not obstacles.read_round(Vector2(door.x, door.z), WALK_M):
		return {}
	if not _asked:
		_asked = true
		_ways = 0
		_spots = _spots_round(door)
	while not _spots.is_empty():
		_spot = _spots[-1]
		_spots.resize(_spots.size() - 1)
		_spot.y = DriveGround.height(simulation_node, Vector2(_spot.x, _spot.z), door.y)
		if absf(_spot.y - door.y) < 6.0 and not _is_road(_spot):
			# The one dear test, so one a frame.
			if machine.has_room(_spot):
				_way = FootWay.new(simulation_node, obstacles, door, PackedVector3Array([_spot]))
			return {}
	_next_place()
	return {}


func _next_place() -> void:
	_places.pop_front()
	_asked = false


func _sort_places() -> void:
	_places.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return a["weight"] > b["weight"])


func _weigh(place: Dictionary) -> void:
	var way: Variant = simulation_node.get_taxi_route(_hospital["stop"], place["stop"])
	if not way is Dictionary:
		return
	var straight := maxf(place["stop"].distance_to(_hospital["stop"]), 1.0)
	place["weight"] *= OFF_ROAD if way.is_empty() else clampf(way["length_m"] / (straight * 1.3), 1.0, OFF_ROAD)


func _is_road(at: Vector3) -> bool:
	return simulation_node.has_method("get_drive_ground") and simulation_node.get_drive_ground(at) == "road"


# The farthest first: they are taken from the end.
static func _spots_round(door: Vector3) -> PackedVector3Array:
	var spots := PackedVector3Array()
	for k in range(CIRCLES_M.size() - 1, -1, -1):
		var count := int(TAU * CIRCLES_M[k] / SPOTS_M)
		for i in count:
			var way := Vector2.from_angle(TAU * i / count) * CIRCLES_M[k]
			spots.append(door + Vector3(way.x, 0.0, way.y))
	return spots


# --- On foot ---------------------------------------------------------------------------------

## A step, once a frame on the way there, of getting to know the ground round `from`, so that
## way_aboard() is found soon after landing.
func survey(from: Vector3) -> void:
	if _ground == null or _ground._start != from:
		_ground = FootWay.survey(simulation_node, obstacles, from, WALK_M)
	_ground.search(SEARCH_US)


## The search for a way from `from` to the machine's nearer door.
func way_aboard(from: Vector3) -> FootWay:
	var way := FootWay.new(simulation_node, obstacles, from, doors(), _keep_off(), ROUND_M)
	way.know(_ground)
	return way


## The search for a way from the machine's door at `from` to `to`.
func way_out(from: Vector3, to: Vector3) -> FootWay:
	return FootWay.new(simulation_node, obstacles, from, PackedVector3Array([to]), _keep_off())


## Where one stands beside the machine's two doors.
func doors() -> PackedVector3Array:
	var beside := PackedVector3Array()
	for side: float in [-1.0, 1.0]:
		beside.append(from_machine(Vector2(DOOR_M.x * side, DOOR_M.y)))
	return beside


## A point of the machine's own frame, x to its right and y to its tail, on its floor's height.
func from_machine(local: Vector2) -> Vector3:
	var out := local.rotated(-machine.heading)
	return machine.at + Vector3(out.x, 0.0, out.y)


func _keep_off() -> Array[FootWay.KeepOff]:
	var all: Array[FootWay.KeepOff] = []
	for rect: Rect2 in [CABIN, TAIL]:
		var place := FootWay.KeepOff.new()
		place.at = Vector2(machine.at.x, machine.at.z)
		place.yaw = machine.heading
		place.rect = rect
		all.append(place)
	return all
