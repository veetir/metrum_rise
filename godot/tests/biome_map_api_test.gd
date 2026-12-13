# SPDX-License-Identifier: GPL-3.0-or-later

## The biome map's bridge (`VEG-41`): a created world has a resolved map at a fresh revision,
## `get_biome_at` names its classes, `get_biome_debug_map` carries one class byte per terrain
## sample with texel-centred bounds, `get_biome_patch` gives a patch's 8 m texture on its land
## cover texels, `get_biome_grid` gives the same classes on the CPU, and the terrain debug view `biome` (15) uploads it and turning the view off
## releases it.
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

	# A patch's biome texture: 8 m texels one past the patch on every side, from the snapshot.
	var patch: Dictionary = simulation.get_biome_patch(Vector2i(0, 0))
	var texels := int(patch.get("width", 0))
	var patch_bytes: PackedByteArray = patch.get("bytes", PackedByteArray())
	var patch_bounds: Vector4 = patch.get("world_bounds", Vector4.ZERO)
	_expect(texels > 2 and int(patch.get("height", 0)) == texels, "a patch texture must be square, got %s" % texels)
	_expect(patch_bytes.size() == texels * texels, "a patch texture must hold a byte per texel")
	_expect(is_equal_approx(patch_bounds.z, texels * 8.0) and is_equal_approx(patch_bounds.x, -WORLD_M * 0.5 - 8.0),
		"patch texels are 8 m from one texel before the patch, got %s" % patch_bounds)
	_expect(int(patch.get("revision", -1)) == simulation.get_biome_map_revision(), "the patch carries the map's revision")
	_expect(simulation.get_biome_patch(Vector2i(-1, 0)).is_empty(), "a patch outside the world has no texture")

	# The CPU grid over the same texels is the patch texture, byte for byte, and each texel is
	# the point query's primary class at its centre.
	var inside := Rect2(patch_bounds.x + 0.5, patch_bounds.y + 0.5, patch_bounds.z - 1.0, patch_bounds.w - 1.0)
	var grid: Dictionary = simulation.get_biome_grid(inside)
	_expect(grid.get("origin", Vector2.INF) == Vector2(patch_bounds.x, patch_bounds.y) and float(grid.get("texel_m", 0.0)) == 8.0,
		"the grid lies on the texture's texels, got %s" % grid.get("origin"))
	_expect(grid.get("bytes", PackedByteArray()) == patch_bytes, "the grid over a patch is its texture")
	var grid_bytes: PackedByteArray = grid.get("bytes", PackedByteArray())
	var grid_width := int(grid.get("width", 0))
	for iz in range(0, int(grid.get("height", 0)), 7):
		for ix in range(0, grid_width, 7):
			var centre: Vector2 = grid["origin"] + (Vector2(ix, iz) + Vector2(0.5, 0.5)) * 8.0
			var primary := int(simulation.get_biome_at(centre.x, centre.y)["primary"])
			_expect(grid_bytes[iz * grid_width + ix] == primary, "grid texel (%d, %d) is the point query's class" % [ix, iz])
	_expect(simulation.get_biome_grid(Rect2(0, 0, 0, 8)).is_empty(), "a rect without area has no grid")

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
