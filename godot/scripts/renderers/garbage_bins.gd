# SPDX-License-Identifier: GPL-3.0-or-later

## The garbage bins and bin sheds of the buildings round the camera (docs/vehicles.md "Garbage
## collection"). Which stand where comes from the simulation, a square of ground at a time; the near ones are
## drawn in full, the rest simpler, and none far off. Sacks lie before those that are overfull, and
## outside a shed. O(squares in reach) a frame, O(bins in reach) when the camera has moved on or a bin
## was taken.
##
## Rust methods called: get_garbage_bins()
extends Node3D

const WindowMaterials := preload("res://scripts/renderers/window_materials.gd")

## As the simulation numbers them (`BinKind`).
enum Kind { SMALL_GREEN, SMALL_BROWN, BIG_GREEN, SHED }

## By kind: near and further away.
const MODELS: Array[Array] = [
	[preload("res://assets/models/garbage/bin_240_green.glb"), preload("res://assets/models/garbage/bin_240_low.glb")],
	[preload("res://assets/models/garbage/bin_240_brown.glb"), preload("res://assets/models/garbage/bin_240_low.glb")],
	[preload("res://assets/models/garbage/bin_660_green.glb"), preload("res://assets/models/garbage/bin_660_low.glb")],
	[preload("res://assets/models/garbage/shed.glb"), preload("res://assets/models/garbage/shed_low.glb")],
]
const SACK := preload("res://assets/models/garbage/sack.glb")
## The simple small bin is green; a brown one is painted over.
const BROWN := Color(0.155, 0.075, 0.035)
const SIDE_M := 64.0
## How far each tier is drawn.
const NEAR_M := 32.0
const FAR_M := 240.0
# The rows are sorted into the tiers anew after so far.
const MOVED_M := 5.0
const FLOATS := 6
## Sacks are drawn this near; a square there is asked for again after so long, one at a time.
const SACKS_M := 130.0
const AGAIN_MS := 3000
const AGAIN_APART_MS := 200
# Where the sacks lie in a bin's own frame, the third on top of the others: a small bin's, a big one's
# and a shed's, clear of its door.
const SACK_PLACES: Array[Array] = [
	[Vector3(0.24, 0.0, 0.70), Vector3(-0.33, 0.0, 0.74), Vector3(-0.03, 0.36, 0.70)],
	[Vector3(0.30, 0.0, 0.76), Vector3(-0.29, 0.0, 0.72), Vector3(0.02, 0.36, 0.72)],
	[Vector3(1.05, 0.0, 3.02), Vector3(1.64, 0.0, 3.06), Vector3(1.34, 0.36, 3.02)],
]
# A shed's own bins stand this near its middle.
const IN_SHED_M := 2.6
# The solid ones are kept in squares of this side, each in every square it reaches into.
const SOLID_M := 4.0
# From a kind's middle to its walls, by kind; the most of them and a car's or a walker's own half width.
const HALVES: Array[Vector2] = [Vector2(0.28, 0.34), Vector2(0.28, 0.34), Vector2(0.66, 0.37), Vector2(1.82, 2.62)]
const SOLID_REACH_M := 2.0

var simulation_node: Node

static var _materials: Dictionary[String, Material] = {}

# By square: the bins' rows, and the squares to be asked for again.
var _rows: Dictionary[Vector2i, PackedFloat32Array] = {}
var _stale: Dictionary[Vector2i, bool] = {}
# When each was last asked for, and any was again.
var _asked: Dictionary[Vector2i, int] = {}
var _again := 0
var _taken: Dictionary[Vector3, bool] = {}
# By square of SOLID_M: where each stands, and yaw and kind.
var _solid: Dictionary[Vector2i, Dictionary] = {}
var _drawn: Array[MultiMeshInstance3D] = []
var _sacks: MultiMeshInstance3D
var _buildings: Node
var _generation := -1
var _at := Vector3.INF
var _is_due := false


func _init(simulation: Node) -> void:
	name = "GarbageBins"
	simulation_node = simulation


func _ready() -> void:
	if not simulation_node.has_method("get_garbage_bins"):
		set_process(false)
		return
	_buildings = get_tree().root.find_child("Buildings", true, false)
	for kind in Kind.values():
		for tier in 2:
			var drawn := _many(_merged(MODELS[kind][tier], kind == Kind.SMALL_BROWN and tier == 1))
			if tier == 1 and kind != Kind.SHED:
				drawn.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
			_drawn.append(drawn)
	_sacks = _many(_merged(SACK))


func _many(mesh: Mesh) -> MultiMeshInstance3D:
	var drawn := MultiMeshInstance3D.new()
	drawn.multimesh = MultiMesh.new()
	drawn.multimesh.transform_format = MultiMesh.TRANSFORM_3D
	drawn.multimesh.mesh = mesh
	add_child(drawn)
	return drawn


## Forgets the city.
func clear() -> void:
	_rows.clear()
	_stale.clear()
	_asked.clear()
	_taken.clear()
	_solid.clear()
	_is_due = true


## Leaves the bin or shed that stands at `at` undrawn, or draws it again.
func take(at: Vector3, is_taken := true) -> void:
	if is_taken:
		_taken[at] = true
	else:
		_taken.erase(at)
	_is_due = true


## The sacks beside the bin at `at` are gone; the simulation tells of new ones.
func clear_sacks(at: Vector3) -> void:
	var square := Vector2i((Vector2(at.x, at.z) / SIDE_M).floor())
	# A building's bins may stand in the next square.
	for near: Vector2i in _rows:
		if maxi(absi(near.x - square.x), absi(near.y - square.y)) > 1:
			continue
		var rows := _rows[near]
		for i in range(0, rows.size(), FLOATS):
			if Vector3(rows[i], rows[i + 1], rows[i + 2]) == at:
				rows[i + 5] = 0.0
				_rows[near] = rows
				_is_due = true
				return


## What stands about `at`: yaw and kind by place, without the ones moved about. O(1).
func solid_at(at: Vector2) -> Dictionary:
	return _solid.get(Vector2i((at / SOLID_M).floor()), {})


## Whether the one at `at` is moved about, so nothing stands there.
func is_taken(at: Vector3) -> bool:
	return _taken.has(at)


# The rows of one square of ground come or go among the solid ones.
func _set_solid(rows: PackedFloat32Array, stands: bool) -> void:
	for i in range(0, rows.size(), FLOATS):
		var place := Vector3(rows[i], rows[i + 1], rows[i + 2])
		var room := HALVES[int(rows[i + 4])].length() + SOLID_REACH_M
		var low := Vector2i(((Vector2(place.x, place.z) - Vector2.ONE * room) / SOLID_M).floor())
		var high := Vector2i(((Vector2(place.x, place.z) + Vector2.ONE * room) / SOLID_M).floor())
		for x in range(low.x, high.x + 1):
			for y in range(low.y, high.y + 1):
				if stands:
					_solid.get_or_add(Vector2i(x, y), {})[place] = Vector2(rows[i + 3], rows[i + 4])
				elif _solid.has(Vector2i(x, y)):
					_solid[Vector2i(x, y)].erase(place)
					if _solid[Vector2i(x, y)].is_empty():
						_solid.erase(Vector2i(x, y))


## A model of its own, for one that is moved about; its lid or door is the second child.
static func make(kind: Kind) -> Node3D:
	return _lit((MODELS[kind][0] as PackedScene).instantiate())


## A sack of its own.
static func make_sack() -> Node3D:
	return _lit(SACK.instantiate())


static func _lit(model: Node3D) -> Node3D:
	for part: MeshInstance3D in model.find_children("*", "MeshInstance3D", true, false):
		for i in part.mesh.get_surface_count():
			part.set_surface_override_material(i, _material(part.mesh.surface_get_material(i)))
	return model


func _process(_delta: float) -> void:
	var camera := get_viewport().get_camera_3d()
	if camera == null:
		return
	var at := camera.global_position
	var generation: int = _buildings.site_rows_generation if _buildings != null else 0
	if generation != _generation:
		_generation = generation
		for square in _rows:
			_stale[square] = true
	_ask_near(Vector2(at.x, at.z))
	if _is_due or at.distance_to(_at) > MOVED_M:
		_at = at
		_is_due = false
		_draw_round(at)


# Asks for the nearest square in reach that is missing or stale, and forgets those left behind.
func _ask_near(at: Vector2) -> void:
	var home := Vector2i((at / SIDE_M).floor())
	var reach := ceili(FAR_M / SIDE_M)
	var best := Vector2i.MAX
	var least := FAR_M + SIDE_M
	var now := Time.get_ticks_msec()
	var oldest := Vector2i.MAX
	var since := now - AGAIN_MS
	for x in range(home.x - reach, home.x + reach + 1):
		for y in range(home.y - reach, home.y + reach + 1):
			var square := Vector2i(x, y)
			var far := at.distance_to((Vector2(square) + Vector2(0.5, 0.5)) * SIDE_M)
			if _rows.has(square) and not _stale.has(square):
				if far < SACKS_M and _asked[square] < since:
					since = _asked[square]
					oldest = square
				continue
			if far < least:
				least = far
				best = square
	if best == Vector2i.MAX and now > _again + AGAIN_APART_MS:
		best = oldest
	if best == Vector2i.MAX:
		return
	_again = now
	var answer: Variant = simulation_node.get_garbage_bins(Vector2(best) * SIDE_M, SIDE_M)
	if answer is bool:
		return
	_asked[best] = now
	if answer["whole"]:
		_stale.erase(best)
	else:
		_stale[best] = true
	if _rows.get(best) != answer["bins"]:
		_set_solid(_rows.get(best, PackedFloat32Array()), false)
		_rows[best] = answer["bins"]
		_set_solid(_rows[best], true)
		_is_due = true
	if _rows.size() > 4 * (2 * reach + 1) * (2 * reach + 1):
		for square: Vector2i in _rows.keys():
			if maxi(absi(square.x - home.x), absi(square.y - home.y)) > reach:
				_set_solid(_rows[square], false)
				_rows.erase(square)
				_stale.erase(square)
				_asked.erase(square)


func _draw_round(at: Vector3) -> void:
	var poses: Array[PackedFloat32Array] = []
	for drawn in _drawn:
		poses.append(PackedFloat32Array())
	var sacks := PackedFloat32Array()
	for rows: PackedFloat32Array in _rows.values():
		# A shed comes before its bins; their sacks lie outside it together.
		var shed := Transform3D.IDENTITY
		var in_shed := -1
		for i in range(0, rows.size(), FLOATS):
			var place := Vector3(rows[i], rows[i + 1], rows[i + 2])
			var far := place.distance_to(at)
			if far > FAR_M:
				continue
			var kind := int(rows[i + 4])
			var pose := Transform3D(Basis(Vector3.UP, rows[i + 3]), place)
			if kind == Kind.SHED:
				shed = pose
				in_shed = 0
			elif in_shed >= 0 and place.distance_to(shed.origin) > IN_SHED_M:
				in_shed = -1
			if far < SACKS_M and rows[i + 5] > 0.0:
				if in_shed >= 0:
					for k in range(in_shed, mini(in_shed + int(rows[i + 5]), 3)):
						_add_sack(sacks, shed, SACK_PLACES[2][k], k)
					in_shed = mini(in_shed + int(rows[i + 5]), 3)
				elif not _taken.has(place):
					for k in int(rows[i + 5]):
						_add_sack(sacks, pose, SACK_PLACES[1 if kind == Kind.BIG_GREEN else 0][k], k)
			if _taken.has(place):
				continue
			var slot := kind * 2 + (1 if far > NEAR_M else 0)
			var c := cos(rows[i + 3])
			var s := sin(rows[i + 3])
			poses[slot].append_array([c, 0.0, s, place.x, 0.0, 1.0, 0.0, place.y, -s, 0.0, c, place.z])
	for i in _drawn.size():
		_fill(_drawn[i], poses[i])
	_fill(_sacks, sacks)


func _fill(drawn: MultiMeshInstance3D, poses: PackedFloat32Array) -> void:
	drawn.visible = not poses.is_empty()
	drawn.multimesh.instance_count = poses.size() / 12
	if drawn.visible:
		drawn.multimesh.buffer = poses


# Sack `k` at `at` in the frame of `of`, each turned its own way.
static func _add_sack(poses: PackedFloat32Array, of: Transform3D, at: Vector3, k: int) -> void:
	var place := of * at
	var turn := fposmod(place.x * 7.3 + place.z * 5.1 + k * 2.4, TAU)
	var c := cos(turn)
	var s := sin(turn)
	poses.append_array([c, 0.0, s, place.x, 0.0, 1.0, 0.0, place.y, -s, 0.0, c, place.z])


# The model's parts as one mesh, a surface for each material.
static func _merged(scene: PackedScene, is_brown := false) -> ArrayMesh:
	var model: Node3D = scene.instantiate()
	var tools: Dictionary[Material, SurfaceTool] = {}
	for part: MeshInstance3D in model.find_children("*", "MeshInstance3D", true, false):
		for i in part.mesh.get_surface_count():
			var source := part.mesh.surface_get_material(i)
			var material := _material(source, is_brown)
			if not tools.has(material):
				tools[material] = SurfaceTool.new()
			tools[material].append_from(part.mesh, i, part.transform)
	model.free()
	var mesh := ArrayMesh.new()
	for material in tools:
		tools[material].commit(mesh)
		mesh.surface_set_material(mesh.get_surface_count() - 1, material)
	return mesh


# The models share their materials by name.
static func _material(source: Material, is_brown := false) -> Material:
	var key := source.resource_name
	is_brown = is_brown and key == "bin_green"
	if is_brown:
		key = "bin_brown_low"
	if not _materials.has(key):
		var from := source as BaseMaterial3D
		if is_brown:
			from = from.duplicate()
			from.albedo_color = BROWN.linear_to_srgb()
		_materials[key] = WindowMaterials.create(from)
	return _materials[key]
