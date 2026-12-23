# SPDX-License-Identifier: GPL-3.0-or-later

## Drive mode's taxi (docs/vehicles.md "Taxi"): who waves, getting in, the way, the pay, and whom the
## simulation is told not to draw.
extends SceneTree

const DriveTaxi := preload("res://scripts/tools/drive_taxi.gd")
const DriftMeter := preload("res://scripts/tools/drift_meter.gd")

var failures := 0


class City extends Node:
	var busy := false
	var riders := PackedInt64Array()
	var walking := PackedInt64Array([1, 2, 3])
	var routes := 0
	func fare(id: int, x: float) -> Dictionary:
		var row := PackedFloat32Array([1, 0, 0, x, 0, 1, 0, 0, 0, 0, 1, 5, 0.2, 0.4, 0, 0])
		return {"id": id, "door": Vector3(400, 0, 8), "stop": Vector3(x, 0, 2), "type": 0, "row": row,
			"place": "Small Barber 1", "home": ""}
	func get_taxi_fares(_near: Vector3, _radius: float, _trip: float, _most: int) -> Variant:
		return false if busy else [fare(1, 40.0), fare(2, 45.0), fare(3, 130.0)]
	func get_taxi_route(from: Vector3, _to: Vector3) -> Variant:
		routes += 1
		return {"length_m": 400.0 - from.x, "points": PackedVector3Array([from, Vector3(400, 0, 2)])}
	func set_taxi_riders(ids: PackedInt64Array) -> Variant:
		if busy:
			return false
		riders = ids
		return PackedInt64Array(Array(ids).filter(func(id: int) -> bool: return id in walking))


func _initialize() -> void:
	call_deferred("_run")


func expect(value: bool, message: String) -> void:
	if not value:
		failures += 1
		push_error("drive_taxi_test: " + message)


func _test_drift() -> void:
	var meter := DriftMeter.new()
	var landed: Array[int] = []
	meter.landed.connect(func(points: int) -> void: landed.append(points))
	for i in 20:
		meter.advance(0.1, 0.05, 20.0)
	expect(meter.points == 0.0, "gripping scores nothing")
	for i in 20:
		meter.advance(0.1, 0.6, 15.0)
	expect(meter.points > 0.0 and landed.is_empty(), "a running drift counts")
	meter.advance(0.5, 0.0, 15.0)
	meter.advance(0.1, -0.6, 15.0)
	expect(landed.is_empty(), "a short pause links two")
	meter.advance(1.0, 0.0, 15.0)
	expect(landed.size() == 1 and landed[0] > 150 and meter.points == 0.0, "its end lands it")
	for i in 20:
		meter.advance(0.1, 0.6, 15.0)
	meter.spoil()
	meter.advance(1.0, 0.0, 15.0)
	expect(landed.size() == 1, "a knock loses it")
	for i in 20:
		meter.advance(0.1, 0.6, 15.0)
	meter.advance(0.02, 0.6, 0.5)
	expect(landed.size() == 2, "sliding to a stop lands it at once")


func _run() -> void:
	var city := City.new()
	var taxi := DriveTaxi.new()
	taxi.simulation_node = city
	root.add_child(city)
	root.add_child(taxi)
	var layer := CanvasLayer.new()
	root.add_child(layer)
	taxi.begin(layer)
	city.busy = true
	taxi.advance(0.1, Vector3.ZERO, 10.0)
	expect(taxi._waving.is_empty(), "a busy simulation is asked again later")
	city.busy = false
	taxi.advance(1.0, Vector3.ZERO, 10.0)
	taxi._process(0.1)
	expect(taxi._waving.size() == 2, "of two people side by side one waves")
	expect(city.riders == PackedInt64Array([1, 3]), "those who wave are drawn here")

	taxi.advance(1.0, Vector3(40, 0, 2), 12.0)
	expect(taxi.state == DriveTaxi.State.LOOKING, "driving past takes nobody in")
	taxi.advance(1.0, Vector3(40, 0, 2), 0.0)
	expect(taxi.state == DriveTaxi.State.BOARDING and taxi.rider.id == 1, "stopping in the ring does")
	expect(taxi._waving.is_empty(), "the others stop waving")
	for i in 40:
		taxi.advance(0.1, Vector3(40, 0, 2), 0.0)
	expect(taxi.state == DriveTaxi.State.RIDING, "the passenger is in")
	taxi._process(0.1)
	expect(city.riders == PackedInt64Array([1]), "only the passenger is left undrawn")
	expect(taxi._path_mesh.visible and absf(taxi._along[-1] - 360.0) < 1.0, "the way lies on the road")

	var asked := city.routes
	taxi.advance(2.0, Vector3(200, 0, 2), 15.0)
	taxi.advance(2.0, Vector3(100, 0, 2), 15.0)
	expect(taxi.state == DriveTaxi.State.RIDING and taxi.earned == 0, "nothing is paid on the way")
	expect(city.routes > asked, "off the way it is looked for again")
	taxi.advance(1.0, Vector3(400, 0, 2), 0.0)
	expect(taxi.earned >= DriveTaxi.FARE and taxi.earned <= DriveTaxi.FARE * DriveTaxi.MOST_TIMES, "arriving pays")
	expect(not taxi._path_mesh.visible and taxi._leaving.size() == 1, "the passenger walks off")

	taxi._process(0.1)
	expect(city.riders.has(1), "whoever still walks in the simulation stays undrawn")
	city.walking = PackedInt64Array([3])
	taxi._process(0.1)
	taxi._told = false
	taxi._process(0.1)
	expect(not 1 in taxi._hidden, "until that walk ends")

	taxi._way_m = 600.0
	taxi._ride_s = 1000.0
	expect(taxi._times() == 1.0 and taxi._pay_now() == DriveTaxi.FARE, "a slow drive pays the plain fare")
	taxi._ride_s = 20.0
	expect(taxi._times() == DriveTaxi.MOST_TIMES, "a fast one several times that")
	var place := func(name: String, home := "") -> String: return DriveTaxi.place_name(name, home)
	expect(place.call("Small Barber 1") == "Barber", "a place without its size and number")
	expect(place.call("House 3 Left", "own") == "Home", "their own home")
	expect(place.call("House 3 Left", "other") == "A friend's home", "someone else's")
	expect(place.call("Steel Mill") == "Steel Mill", "a plain name stays")
	expect(place.call("") == "Across town", "a nameless building still reads as somewhere")

	taxi.rider = DriveTaxi.Person.new()
	taxi.rider.name = "Aino"
	taxi.state = DriveTaxi.State.RIDING
	taxi.drifted(1000)
	expect(taxi._drift_tip == 0, "not everyone likes a drift")
	taxi.rider.likes_drifts = true
	taxi.drifted(DriveTaxi.DRIFT_POINTS * 2)
	expect(taxi._drift_tip == 2, "who does tips for it")
	taxi.drifted(100000)
	expect(taxi._drift_tip == DriveTaxi.MOST_DRIFT_TIP, "up to so much a ride")
	taxi.rider = null
	taxi.state = DriveTaxi.State.LOOKING
	_test_drift()
	expect(not taxi.let_out(), "there is nobody to let out")
	taxi.end()
	taxi._process(0.1)
	expect(city.riders.is_empty() and taxi.state == DriveTaxi.State.OFF, "at the end nobody is left undrawn")
	print("drive_taxi_test: %s" % ("OK" if failures == 0 else "%d failures" % failures))
	quit(1 if failures else 0)
