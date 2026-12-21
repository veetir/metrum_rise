# SPDX-License-Identifier: GPL-3.0-or-later

## The shore's lilies float on the water the game draws, at every level, and its upright plants
## bend in the wind (VEG-47). A lily's instance stands FLOAT_M over the drawn surface (the water
## level plus water.gdshader's lift), or SUNK_M under it for about SUNK_SHARE of the pads; its
## full and reduced models draw at that instance, and its impostor lies in the plane through it.
## The lakeshore's upright forms carry their height to the floor material, which bends them; the
## lilies, stones and mats carry none. Runs headless; with a vegetation pack it also checks the
## pack's models.
extends SceneTree

const Floor := preload("res://scripts/renderers/understory_floor.gd")
const VegetationPack := preload("res://scripts/renderers/vegetation_pack.gd")

var _failures := 0

func _initialize() -> void:
	_drawn_surface()
	_levels()
	_wind()
	if _failures > 0:
		push_error("shore_float_wind_test: %d failures" % _failures)
		quit(1)
		return
	print("shore_float_wind_test: ok")
	quit(0)

# The lift is water.gdshader's own constant, and each pad floats over the drawn surface or lies
# under it, the sunk ones a share near SUNK_SHARE.
func _drawn_surface() -> void:
	var code := FileAccess.get_file_as_string("res://assets/materials/water.gdshader")
	_expect(code.contains("const float WATER_SURFACE_LIFT_M = %s;" % str(Floor.WATER_SURFACE_LIFT_M)),
		"the floor's lift is water.gdshader's")
	var n := 25
	var ground := _water_ground(n, 5.0, 0.5)
	var drawn := 5.0 + Floor.WATER_SURFACE_LIFT_M
	var sunk := 0
	var total := 0
	for j in 40:
		for i in 40:
			var xz := Vector2(i, j) * 0.3 + Vector2(0.37, 0.11)
			var y := Floor._water_height(ground, Vector2.ZERO, 1.0, xz, true)
			total += 1
			if absf(y - (drawn - Floor.SUNK_M)) < 1e-4:
				sunk += 1
			else:
				_near(y, drawn + Floor.FLOAT_M, "a pad floats over the drawn water at %s" % xz)
	var share := float(sunk) / total
	_expect(absf(share - Floor.SUNK_SHARE) < 0.05, "sunk share %f" % share)

# One shore tile of lilies and a reed stamped at band 0, where every level is drawn: each lily
# level draws at the same instance, which floats or sinks as above; the lily's impostor lies on
# the water (custom y 2) and keeps still, the reed's stands (custom y 0) and bends by its height.
func _levels() -> void:
	var floor_node: Node3D = Floor.new()
	var placements := []
	for k in 30:
		placements.append({"name": "lily_0", "x": -5.5 + k * 0.37, "y": -4.0 + (k % 7) * 1.1,
			"yaw": k * 0.7, "size": 1.0})
	placements.append({"name": "reed_0", "x": 2.0, "y": 2.0, "yaw": 0.0, "size": 1.0})
	floor_node._sets = {"lakeshore": floor_node._pack_tiles({"tiles": [{"placements": placements}]})}
	floor_node._impostor_layers = {"lily_0": 0, "reed_0": 1}
	var n := 25
	# Packed arrays copy on assignment: build the bytes, then hand them over.
	var bytes := PackedByteArray()
	for j in 6:
		for i in 6:
			bytes.append_array(PackedByteArray([0, 0, 255, 7 if i == 0 else 11]))
	var biome := {"world_bounds": Vector4(-8, -8, 48, 48), "width": 6, "height": 6, "bytes": bytes}
	var build := {"origin": Vector2.ZERO, "n": n, "level": 0, "ground": _water_ground(n, 5.0, 0.5),
		"biome": biome, "transforms": {}, Floor.IMPOSTOR_KEY: [], Floor.WATER_IMPOSTOR_KEY: []}
	# A full reed bed and lily cover (get_water_plant_grid), so every water placement stands.
	var full := PackedByteArray()
	full.resize(36)
	full.fill(255)
	build["plants"] = {"origin": Vector2(-8, -8), "texel_m": 8.0, "width": 6, "height": 6,
		"reed": full, "lily": full}
	floor_node._stamp_tile(build, Vector2i(0, 0))
	var transforms: Dictionary = build["transforms"]
	var drawn := 5.0 + Floor.WATER_SURFACE_LIFT_M
	var heights := {}
	for level: String in ["lily_0", "lily_0_lod1"]:
		var ys := []
		for group: String in transforms:
			if group.get_slice("#", 0) == level:
				for at: Transform3D in transforms[group]:
					ys.append(snappedf(at.origin.y, 0.0001))
		# A level's groups follow its own cells, so only the heights themselves compare.
		ys.sort()
		heights[level] = ys
	# The impostors' transforms run parallel to their custom data.
	var impostor_ys := []
	var custom: Array = build[Floor.IMPOSTOR_KEY]
	for k in custom.size():
		if int((custom[k] as Color).r) == 0:
			impostor_ys.append(snappedf((transforms[Floor.IMPOSTOR_KEY][k] as Transform3D).origin.y, 0.0001))
	impostor_ys.sort()
	var lilies: Array = heights["lily_0"]
	_expect(lilies.size() == 30, "every lily drawn, got %d" % lilies.size())
	_expect(heights["lily_0_lod1"] == lilies, "the reduced model at the full model's height")
	_expect(impostor_ys == lilies, "the impostor at the full model's height")
	for y: float in lilies:
		_expect(absf(y - (drawn + Floor.FLOAT_M)) < 1e-3 or absf(y - (drawn - Floor.SUNK_M)) < 1e-3,
			"a lily floats or sinks: %f" % y)
	_expect(lilies.count(snappedf(drawn + Floor.FLOAT_M, 0.0001)) > lilies.size() / 2,
		"most lilies float")
	_expect(custom.size() == 31, "an impostor per plant, got %d" % custom.size())
	for datum: Color in custom:
		if int(datum.r) == 0:
			_expect(datum.g == 2.0 and datum.b == 0.0, "a lily's impostor lies on the water, still: %s" % datum)
		else:
			_expect(datum.g == 0.0, "a reed's impostor stands: %s" % datum)
			if VegetationPack.available():
				_expect(datum.b > 1.5, "a reed's impostor bends by its height: %s" % datum)
	floor_node.free()

# The opaque floor material bends a plant by floor_sway_height_m, which the lakeshore's upright
# forms set and the rest leave at 0; the impostor bends and floats in its own shader.
func _wind() -> void:
	var windows := FileAccess.get_file_as_string("res://scripts/shaders/building_windows.gdshader")
	_expect(windows.contains("instance uniform float floor_sway_height_m")
		and windows.contains("floor_wind_bend("), "the floor material carries the wind")
	var impostor := FileAccess.get_file_as_string("res://scripts/shaders/floor_impostor.gdshaderinc")
	_expect(impostor.contains("INSTANCE_CUSTOM.y > 1.5") and impostor.contains("floor_wind_bend("),
		"the floor impostor floats pads and bends plants")
	var grass := FileAccess.get_file_as_string("res://scripts/shaders/grass.gdshader")
	_expect(grass.contains("grass_wind_lean("), "the grass bends by the same lean")
	if not VegetationPack.available():
		return
	var floor_node: Node3D = Floor.new()
	for model: String in ["shore_reed_0", "shore_reed_0_lod1", "shore_sedge_0", "shore_meadowsweet_0",
			"shore_gale_0", "shore_willow_0", "reed_0"]:
		var height: float = floor_node._sway_height(model)
		_expect(height > 0.5, "%s sways by its height, got %f" % [model, height])
		var material := floor_node._mesh(model).surface_get_material(0) as ShaderMaterial
		_expect(material != null and material.shader.code.contains("floor_sway_height_m"),
			"%s draws with the floor's wind material" % model)
	for model: String in ["lily_0", "lily_0_lod1", "shore_stone_0", "heath_heather_0", "lichen_0"]:
		_expect(floor_node._sway_height(model) == 0.0, "%s keeps still" % model)
	floor_node.free()

# A lattice of `n` points a side at 1 m, all water `depth` deep standing at `level`.
static func _water_ground(n: int, level: float, depth: float) -> Dictionary:
	var heights := PackedFloat32Array()
	var depths := PackedFloat32Array()
	var levels := PackedFloat32Array()
	for i in n * n:
		heights.append(level - depth)
		depths.append(depth)
		levels.append(level)
	var open := PackedByteArray()
	open.resize(n * n)
	return {"n": n, "heights": heights, "water_depth": depths, "water_level": levels, "open": open}

func _near(value: float, expected: float, message: String) -> void:
	_expect(absf(value - expected) < 1e-4, "%s: %f, expected %f" % [message, value, expected])

func _expect(condition: bool, message: String) -> void:
	if not condition:
		_failures += 1
		push_error(message)
