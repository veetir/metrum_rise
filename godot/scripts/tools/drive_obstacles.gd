# SPDX-License-Identifier: GPL-3.0-or-later

## What stops the driven car (docs/vehicles.md "Drive mode"): buildings, trees, rocks, hedges,
## fences, yard props and lamp posts are solid; road signs and marker posts are knocked over.
## Outlines seen from above, read once per CELL_M square as the car comes near and kept for the
## drive. One square is read a frame; a test costs the shapes in the squares under the car.
##
## Rust methods called: pick_building_at(), get_building_info_at(), get_decorative_tree_patch(),
## get_vegetation_hedge_runs(), get_lot_fences(), get_lot_fence_catalogue()
extends RefCounted

const TreeSpecies := preload("res://scripts/renderers/tree_species.gd")
const Vegetation := preload("res://scripts/renderers/vegetation.gd")
const RoadSigns := preload("res://scripts/renderers/road_signs.gd")

const CELL_M := 32.0
# The chunks of get_lot_fences().
const FENCE_CHUNK_M := 512.0
# Buildings are found by asking at points this far apart.
const BUILDING_STEP_M := 4.0
const TRUNK_RADIUS_M := 0.22
const ROCK_RADIUS_M := 0.5
const LAMP_RADIUS_M := 0.12
const SIGN_RADIUS_M := 0.1
const HEDGE_HALF_WIDTH_M := 0.45
# A thing lower than this is driven over.
const LOWEST_M := 0.35
# A shape this far above or below the car is on another level.
const LEVEL_M := 3.0


## An outline from above: a polygon, or a circle round `centre` when `points` is empty.
class Shape:
	var points := PackedVector2Array()
	var centre := Vector2.ZERO
	var reach := 0.0
	var base_y := 0.0
	# A road sign: its chunk, kind and place among the chunk's signs of that kind.
	var sign_at: Array = []


var simulation_node: Node
var _signs: Node
var _lamps: Node
var _cells: Dictionary[Vector2i, Array] = {}
# Fence shapes waiting for a square not read yet, and the fence rows of chunks not read yet.
var _fences: Dictionary[Vector2i, Array] = {}
var _fence_rows: Dictionary[Vector2i, PackedFloat32Array] = {}
# Each fence piece's box, by code.
var _fence_boxes: Dictionary[int, AABB] = {}


## Forgets the last drive's shapes and reads the squares round `at`.
func begin(simulation: Node, tree: SceneTree, at: Vector2) -> void:
	simulation_node = simulation
	_signs = tree.root.find_child("RoadSigns", true, false)
	_lamps = tree.root.find_child("StreetLights", true, false)
	_cells.clear()
	_fences.clear()
	_fence_rows.clear()
	_fence_boxes.clear()
	_find_fences(tree.root.find_child("LotFences", true, false))
	for x in range(-1, 2):
		for z in range(-1, 2):
			_read(_key(at) + Vector2i(x, z))


## Reads the nearest square not read yet round `at` and where the car is about to be.
func follow(at: Vector2, velocity: Vector2) -> void:
	for centre: Vector2i in [_key(at), _key(at + velocity * 0.7)]:
		for ring in 2:
			for x in range(-ring, ring + 1):
				for z in range(-ring, ring + 1):
					if not _cells.has(centre + Vector2i(x, z)):
						_read(centre + Vector2i(x, z))
						return


## The first shape a circle at `at` (height `y`) overlaps: `{shape, normal, depth}`, or empty.
func hit(at: Vector2, radius: float, y: float) -> Dictionary:
	for shape: Shape in _cells.get(_key(at), []):
		var room := shape.reach + radius
		if absf(shape.base_y - y) > LEVEL_M or at.distance_squared_to(shape.centre) > room * room:
			continue
		if shape.points.is_empty():
			var away := at - shape.centre
			var distance := away.length()
			return {"shape": shape, "depth": room - distance,
				"normal": away / distance if distance > 0.001 else Vector2.RIGHT}
		var nearest := Vector2.ZERO
		var best := INF
		for i in shape.points.size():
			var on := Geometry2D.get_closest_point_to_segment(
				at, shape.points[i], shape.points[(i + 1) % shape.points.size()])
			var d := at.distance_squared_to(on)
			if d < best:
				best = d
				nearest = on
		best = sqrt(best)
		var inside := Geometry2D.is_point_in_polygon(at, shape.points)
		if not inside and best >= radius:
			continue
		var out := (nearest - at if inside else at - nearest)
		if out.length() < 0.001:
			out = at - shape.centre
		return {"shape": shape, "normal": out.normalized(), "depth": radius + best if inside else radius - best}
	return {}


## Knocks sign `shape` over, away from `push`.
func knock_over(shape: Shape, push: Vector2) -> void:
	for cell: Array in _cells.values():
		cell.erase(shape)
	if is_instance_valid(_signs):
		_signs.knock_over(shape.sign_at[0], shape.sign_at[1], shape.sign_at[2], push)


func _key(at: Vector2) -> Vector2i:
	return Vector2i((at / CELL_M).floor())


func _read(key: Vector2i) -> void:
	var origin := Vector2(key) * CELL_M
	_read_fences(Vector2i((origin / FENCE_CHUNK_M).floor()))
	_cells[key] = []
	for shape: Shape in _fences.get(key, []):
		_cells[key].append(shape)
	if simulation_node.has_method("pick_building_at"):
		_read_buildings(key, origin)
	if simulation_node.has_method("get_decorative_tree_patch"):
		_read_plants(key, origin)
	_read_poses(key, origin, _lamps, LAMP_RADIUS_M)
	_read_poses(key, origin, _signs, SIGN_RADIUS_M)


# Also into the squares beside it that a shape reaches, when they are read already or later.
func _add(shape: Shape, home: Vector2i) -> void:
	for x in range(-1, 2):
		for z in range(-1, 2):
			var key := home + Vector2i(x, z)
			var square := Rect2(Vector2(key) * CELL_M, Vector2.ONE * CELL_M)
			if key == home or square.grow(shape.reach + 2.0).has_point(shape.centre):
				if not _cells.has(key):
					_fences.get_or_add(key, []).append(shape)
				else:
					_cells[key].append(shape)


func _read_buildings(key: Vector2i, origin: Vector2) -> void:
	var seen := {}
	var steps := int(CELL_M / BUILDING_STEP_M)
	for i in steps * steps:
		var at := origin + (Vector2(i % steps, i / steps) + Vector2(0.5, 0.5)) * BUILDING_STEP_M
		var lot: Variant = simulation_node.pick_building_at(at.x, at.y)
		if lot == null or seen.has(lot):
			continue
		seen[lot] = true
		var outline: PackedVector3Array = simulation_node.get_building_info_at(lot.x, lot.y).get("footprint", PackedVector3Array())
		if outline.size() < 3:
			continue
		var points := PackedVector2Array()
		for corner in outline:
			points.append(Vector2(corner.x, corner.z))
		# This square only: every square the building covers finds it itself.
		_cells[key].append(_polygon(points, outline[0].y))


func _read_plants(key: Vector2i, origin: Vector2) -> void:
	var plants: PackedFloat32Array = simulation_node.get_decorative_tree_patch(origin, CELL_M, false)
	for i in range(0, plants.size() - 5, 6):
		var species := int(plants[i + 5]) & ((1 << Vegetation.SPECIES_BITS) - 1)
		if species == TreeSpecies.BUSH:
			continue
		var radius := (ROCK_RADIUS_M if species == TreeSpecies.ROCK else TRUNK_RADIUS_M) * plants[i + 4]
		if species == TreeSpecies.ROCK and radius < LOWEST_M:
			continue
		_add(_circle(Vector2(plants[i], plants[i + 2]), radius, plants[i + 1]), key)
	var hedges: PackedFloat32Array = simulation_node.get_vegetation_hedge_runs(origin, CELL_M)
	for i in range(0, hedges.size() - 6, 7):
		var along := Vector2(cos(hedges[i + 3]), -sin(hedges[i + 3])) * hedges[i + 4] * 0.5
		_add(_box(Vector2(hedges[i], hedges[i + 2]), along, along.orthogonal().normalized() * HEDGE_HALF_WIDTH_M,
			hedges[i + 1]), key)


# Lamp posts or signs: five floats each, `x, y, z, yaw, kind` from their chunk's origin.
func _read_poses(key: Vector2i, origin: Vector2, renderer: Node, radius: float) -> void:
	if renderer == null:
		return
	var square := Rect2(origin, Vector2.ONE * CELL_M)
	for chunk: Vector2i in renderer.poses:
		var base: Vector3 = renderer.poses[chunk][0]
		var poses: PackedFloat32Array = renderer.poses[chunk][1]
		var counts := {}
		for i in range(0, poses.size() - 4, 5):
			var kind := int(poses[i + 4])
			var nth: int = counts.get(kind, 0)
			counts[kind] = nth + 1
			var at := Vector2(base.x + poses[i], base.z + poses[i + 2])
			if not square.has_point(at):
				continue
			var shape := _circle(at, radius, base.y + poses[i + 1])
			if renderer == _signs:
				shape.sign_at = [chunk, kind, nth]
			_add(shape, key)


func _find_fences(renderer: Node) -> void:
	if renderer == null or not simulation_node.has_method("get_lot_fences"):
		return
	for piece: Dictionary in simulation_node.get_lot_fence_catalogue().get("pieces", []):
		var mesh: Mesh = renderer._resources.load_mesh(piece["lods"][0])
		if mesh != null and mesh.get_aabb().size.y > LOWEST_M:
			_fence_boxes[int(piece["code"])] = mesh.get_aabb()
	for chunk: Dictionary in simulation_node.get_lot_fences(-1, 0).get("chunks", []):
		_fence_rows[chunk["chunk"]] = chunk["rows"]


# Every fence bay, post, gate and yard prop of a chunk, once: a row is a 3 x 4 transform, the
# piece's code and its variant.
func _read_fences(chunk: Vector2i) -> void:
	if not _fence_rows.has(chunk):
		return
	var rows := _fence_rows[chunk]
	_fence_rows.erase(chunk)
	for i in range(0, rows.size() - 15, 16):
		if not _fence_boxes.has(int(rows[i + 12])):
			continue
		var box := _fence_boxes[int(rows[i + 12])]
		var x := Vector2(rows[i], rows[i + 8])
		var z := Vector2(rows[i + 2], rows[i + 10])
		var at := Vector2(rows[i + 3], rows[i + 11])
		var middle := box.get_center()
		_add(_box(at + x * middle.x + z * middle.z, x * box.size.x * 0.5, z * maxf(box.size.z * 0.5, 0.05),
			rows[i + 7]), _key(at))


func _circle(centre: Vector2, radius: float, base_y: float) -> Shape:
	var shape := Shape.new()
	shape.centre = centre
	shape.reach = radius
	shape.base_y = base_y
	return shape


func _box(centre: Vector2, along: Vector2, across: Vector2, base_y: float) -> Shape:
	return _polygon(PackedVector2Array([centre - along - across, centre + along - across,
		centre + along + across, centre - along + across]), base_y)


func _polygon(points: PackedVector2Array, base_y: float) -> Shape:
	var shape := Shape.new()
	for point in points:
		shape.centre += point / points.size()
	for point in points:
		shape.reach = maxf(shape.reach, shape.centre.distance_to(point))
	shape.points = points
	shape.base_y = base_y
	return shape
