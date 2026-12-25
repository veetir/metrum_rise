# SPDX-License-Identifier: GPL-3.0-or-later

## Leaves and grit along the kerbs near the player, for the street sweeper to take
## (`street_litter.gdshader`). Each street's pieces follow from its number alone, so they lie where
## they lay when the player comes back; the shader knows which of them have been swept. Streets are
## filled one at a time as they come near, and let go of when far: O(pieces of that street).
extends Node3D

const SHADER := preload("res://scripts/shaders/street_litter.gdshader")
const NEAR_M := 85.0
const FAR_M := 115.0
const LEAVES_A_METRE := 22.0
const STONES_A_METRE := 12.0
const AT_MOST := 3000
const MOVED_M := 8.0
# Reading the city's streets takes no more than this a frame.
const READ_US := 700
# An end of a street is a junction for so long.
const END_M := 6.0
const LIFT_M := 0.012
const LEAF_COLORS: Array[Color] = [Color(0.36, 0.20, 0.035), Color(0.42, 0.27, 0.05), Color(0.20, 0.10, 0.03),
	Color(0.13, 0.075, 0.035), Color(0.30, 0.09, 0.025), Color(0.23, 0.17, 0.06)]

## How much lies about, 0 to 1.
var amount := 0.6

var _city: Object
var _read := 0
var _all_read := false
# Every street: its line's box on the ground.
var _boxes: Array[Rect2] = []
var _shown: Dictionary[int, MultiMeshInstance3D] = {}
var _waiting: Array[int] = []
var _at := Vector3.INF
var _paint: ShaderMaterial
var _piece: ArrayMesh


func _init(simulation_node: Object) -> void:
	name = "StreetLitter"
	_city = simulation_node
	_paint = ShaderMaterial.new()
	_paint.shader = SHADER
	_piece = leaf()
	_piece.surface_set_material(0, _paint)


func follow(at: Vector3) -> void:
	if not _all_read:
		_read_streets()
	if _at.distance_to(at) > MOVED_M:
		_at = at
		_choose()
	if not _waiting.is_empty():
		_fill(_waiting.pop_front())


## The menu's pipeline prewarm templates (`RENDER-43`).
static func pipeline_prewarm_surfaces() -> Array:
	var paint := ShaderMaterial.new()
	paint.shader = SHADER
	var pieces := MultiMesh.new()
	pieces.transform_format = MultiMesh.TRANSFORM_3D
	pieces.use_colors = true
	pieces.use_custom_data = true
	pieces.mesh = leaf()
	pieces.instance_count = 1
	return [[pieces, paint]]


## One leaf of 1 m, curled, its stalk to the back; a stone is the same mesh made small and thick.
static func leaf() -> ArrayMesh:
	var rim: Array[Vector3] = [Vector3(0, 0.10, 0.62), Vector3(0.30, 0.16, 0.26), Vector3(0.42, 0.24, -0.02), Vector3(0.24, 0.12, -0.34), Vector3(0, 0.22, -0.62),
		Vector3(-0.24, 0.09, -0.34), Vector3(-0.42, 0.20, -0.02), Vector3(-0.30, 0.20, 0.26)]
	var tool := SurfaceTool.new()
	tool.begin(Mesh.PRIMITIVE_TRIANGLES)
	for i in rim.size():
		var next := rim[(i + 1) % rim.size()]
		var flat := (next - Vector3.ZERO).cross(rim[i]).normalized()
		for corner: Vector3 in [Vector3.ZERO, rim[i], next]:
			tool.set_normal(flat if flat.y > 0.0 else -flat)
			tool.set_color(Color.WHITE)
			tool.add_vertex(corner)
	return tool.commit()


func _read_streets() -> void:
	var until := Time.get_ticks_usec() + READ_US
	while Time.get_ticks_usec() < until:
		var line: PackedVector3Array = _city.get_edge_geometry_3d(_read)
		if line.is_empty() and _city.get_edge_nodes(_read) == _city.get_edge_nodes(-1):
			_all_read = true
			_at = Vector3.INF
			return
		var box := Rect2()
		# A tunnel has no weather.
		if line.size() > 1 and _city.get_edge_class(_read) != 2:
			box = Rect2(line[0].x, line[0].z, 0.0, 0.0)
			for point in line:
				box = box.expand(Vector2(point.x, point.z))
		_boxes.append(box)
		_read += 1


func _choose() -> void:
	var here := Vector2(_at.x, _at.z)
	_waiting.clear()
	for street in _boxes.size():
		if _boxes[street].size == Vector2.ZERO:
			continue
		var off := here.distance_to(here.clamp(_boxes[street].position, _boxes[street].end))
		if _shown.has(street):
			if off > FAR_M:
				_shown[street].queue_free()
				_shown.erase(street)
		elif off < NEAR_M:
			_waiting.append(street)


func _fill(street: int) -> void:
	var line: PackedVector3Array = _city.get_edge_geometry_3d(street)
	if line.size() < 2:
		return
	var long := 0.0
	for i in line.size() - 1:
		long += line[i].distance_to(line[i + 1])
	var section: Dictionary = _city.get_edge_cross_section(street)
	var half := _carriageway(street, section) * 0.5
	var span := long - 2.0 * END_M
	if span <= 1.0 or half <= 1.0:
		return
	var dice := RandomNumberGenerator.new()
	dice.seed = street * 7919 + 13
	var leaves := mini(int(span * LEAVES_A_METRE * amount * dice.randf_range(0.5, 1.4)), AT_MOST)
	var stones := mini(int(span * STONES_A_METRE * amount), AT_MOST)
	var pieces := MultiMesh.new()
	pieces.transform_format = MultiMesh.TRANSFORM_3D
	pieces.use_colors = true
	pieces.use_custom_data = true
	pieces.mesh = _piece
	pieces.instance_count = leaves + stones
	var from := line[line.size() / 2]
	var heaps := maxi(int(span / 9.0), 1)
	for i in leaves + stones:
		var is_leaf := i < leaves
		var along := dice.randf() * span
		# Leaves gather in drifts; sand does not.
		if is_leaf and dice.randf() < 0.6:
			var heap := dice.randi_range(0, heaps - 1)
			along = clampf((heap + 0.5 + 0.35 * sin(heap * 12.9 + street)) * span / heaps + dice.randfn(0.0, 0.8), 0.0, span)
		var side := 1.0 if dice.randf() < 0.5 else -1.0
		# Against the kerb, fewer and fewer towards the middle.
		var inward := minf(absf(dice.randfn(0.0, 0.42)) + 0.04, half) if dice.randf() < 0.86 else dice.randf() * half
		var spot := _on_line(line, along + END_M, side * (half - inward))
		var size := dice.randf_range(0.055, 0.115) if is_leaf else dice.randf_range(0.012, 0.03)
		var tilt := 0.35 if is_leaf else 3.0
		var basis := Basis.from_euler(Vector3(dice.randfn(0.0, tilt), dice.randf() * TAU, dice.randfn(0.0, tilt)))
		basis = basis * Basis.from_scale(Vector3(size, size * (1.0 if is_leaf else 2.4), size))
		pieces.set_instance_transform(i, Transform3D(basis, spot + Vector3.UP * (LIFT_M if is_leaf else size * 0.4) - from))
		var color: Color = LEAF_COLORS[dice.randi_range(0, LEAF_COLORS.size() - 1)] * dice.randf_range(0.7, 1.25) if is_leaf \
			else Color(0.30, 0.27, 0.24) * dice.randf_range(0.5, 1.4)
		pieces.set_instance_color(i, color)
		pieces.set_instance_custom_data(i, Color(dice.randf(), dice.randf(), dice.randf(), 1.0 if is_leaf else 0.0))
	var node := MultiMeshInstance3D.new()
	node.multimesh = pieces
	node.position = from
	node.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	node.visibility_range_end = 130.0
	# The pieces leave the box while they fly.
	node.extra_cull_margin = 4.0
	add_child(node)
	_shown[street] = node


# The width between the kerbs.
func _carriageway(street: int, section: Dictionary) -> float:
	var width: float = _city.get_edge_width(street)
	if section.has("footpath_width_m"):
		return 0.0
	return width


static func _on_line(line: PackedVector3Array, along: float, aside: float) -> Vector3:
	for i in line.size() - 1:
		var step := line[i + 1] - line[i]
		var long := step.length()
		if along <= long or i == line.size() - 2:
			var flat := Vector3(-step.z, 0.0, step.x).normalized()
			return line[i] + step * (along / maxf(long, 0.001)) + flat * aside
		along -= long
	return line[0]
