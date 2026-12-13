# SPDX-License-Identifier: GPL-3.0-or-later

## The biome map's bridge (`VEG-41`): a created world has a resolved map at a fresh revision,
## `get_biome_at` names its classes, `get_biome_debug_map` carries one class byte per terrain
## sample with texel-centred bounds, and the terrain debug view `biome` (15) uploads it and
## turning the view off releases it.
extends SceneTree

const WORLD_M := 1024.0
const CELL_M := 8.0
const TerrainBiomeDebug := preload("res://scripts/renderers/terrain_biome_debug.gd")

var _failures := 0

func _initialize() -> void:
	call_deferred("_run")

func _expect(condition: bool, message: String) -> void:
	if not condition:
		_failures += 1
		push_error(message)

func _run() -> void:
	var simulation := SimulationNode.new()
	root.add_child(simulation)
	var before := simulation.get_biome_map_revision()
	_expect(simulation.create_blank_world(WORLD_M, WORLD_M, CELL_M, 0.0), "the world must be created")
	_expect(simulation.get_biome_map_revision() > before, "a created world must resolve a new map")

	var probe: Dictionary = simulation.get_biome_at(10.0, -20.0)
	for key in ["primary", "secondary", "primary_name", "secondary_name", "blend"]:
		_expect(probe.has(key), "get_biome_at must carry %s" % key)
	# A flat world without biome data is forest or meadow, wherever the stands fall.
	_expect(str(probe.get("primary_name", "")) in ["mesic_forest", "meadow"],
		"a flat blank world is forest or meadow, got %s" % probe.get("primary_name"))
	_expect(float(probe.get("blend", -1.0)) >= 0.0 and float(probe.get("blend", 1.0)) <= 0.5,
		"blend must lie in 0..0.5")

	var map: Dictionary = simulation.get_biome_debug_map()
	var samples := int(WORLD_M / CELL_M) + 1
	_expect(int(map.get("width", 0)) == samples and int(map.get("height", 0)) == samples,
		"the debug map must be one texel per terrain sample, got %s x %s" % [map.get("width"), map.get("height")])
	var data: PackedByteArray = map.get("data", PackedByteArray())
	_expect(data.size() == samples * samples, "the debug map must hold a byte per sample")
	var bounds: Vector4 = map.get("bounds", Vector4.ZERO)
	_expect(bounds.is_equal_approx(Vector4(-WORLD_M * 0.5 - CELL_M * 0.5, -WORLD_M * 0.5 - CELL_M * 0.5,
		samples * CELL_M, samples * CELL_M)), "texel centres must sit on the samples, got %s" % bounds)
	var in_range := true
	for value in data:
		in_range = in_range and value < 12
	_expect(in_range, "every byte must be a class id")
	_expect(int(map.get("revision", -1)) == simulation.get_biome_map_revision(), "the map carries its revision")

	# The debug view uploads the map while it is on and releases it when it is off.
	var debug := TerrainBiomeDebug.new()
	MetrumDebug.set_visual_mode("terrain_visual", "biome")
	debug.sync(simulation)
	_expect(debug._texture != null, "the biome view must upload the map")
	_expect(debug._texture.get_width() == samples, "the uploaded map must keep its size")
	MetrumDebug.set_visual_mode("terrain_visual", "off")
	debug.sync(simulation)
	_expect(debug._texture == null, "turning the view off must release the map")

	simulation.queue_free()
	await process_frame
	quit(0 if _failures == 0 else 1)
