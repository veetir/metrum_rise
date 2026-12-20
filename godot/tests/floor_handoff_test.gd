# SPDX-License-Identifier: GPL-3.0-or-later

## Far cards yield only to published land and water levels, including negative keys.
extends SceneTree

const Floor := preload("res://scripts/renderers/understory_floor.gd")

class Heights:
	extends Node
	var reads := 0

	func get_biome_map_installed_revision() -> int:
		return 1

	func get_biome_generation(_origin: Vector2, span: float) -> int:
		return 3 if span <= Floor.FAR_CHUNK_M else 8

	func get_floor_ceiling(origin: Vector2, _span: float) -> float:
		reads += 1
		return 95.0 if origin.x < 0 else 0.0

func _initialize() -> void:
	var draw := Floor.RangedDraw.new()
	draw.roots = AABB(Vector3(-2, 0, -2), Vector3(4, 3, 4))
	draw.end_squared = 144.0
	draw.update_range(Vector3(0, 16, 0))
	assert(not draw.visible)
	draw.update_range(Vector3(1, 15, 1))
	assert(draw.visible)
	draw.free()
	var floor_node := Floor.new()
	var heights := Heights.new()
	floor_node._sim = heights
	var parent := Vector2i(-1, -1)
	assert(Floor.FAR_CHUNK_M == 4 * Floor.CHUNK_M)
	assert(floor_node._child_progress(parent, true) == Vector4.ZERO)
	var chunk := Floor.Chunk.new()
	floor_node._chunks[Vector2i(-1, -1)] = chunk
	assert(floor_node._child_progress(parent, false) == Vector4.ZERO)
	assert(floor_node._child_progress(parent, true).w == 4 << 12)
	chunk.individuals = true
	chunk.progress = 1
	chunk.previous_water = true
	assert(floor_node._child_progress(parent, false).w == 1 << 12)
	assert(floor_node._child_progress(parent, true).w == 4 << 12)
	for frame in 3:
		floor_node._advance_fades()
	assert(floor_node._child_progress(parent, false).w == 4 << 12)
	chunk.previous_land = true
	chunk.individuals = false
	chunk.progress = 2
	assert(floor_node._child_progress(parent, false).w == 10 << 12)
	chunk.progress = Floor.FADE_STEPS
	assert(floor_node._child_progress(parent, false) == Vector4.ZERO)
	var soil := MeshInstance3D.new()
	chunk.retiring_duff = soil
	chunk.soil_step = 0
	for frame in Floor.FADE_STEPS:
		assert(soil.visible)
		floor_node._advance_fades()
	assert(not soil.visible and chunk.retiring_duff == null)
	soil.free()
	# A stale draw stays live and precedes a closer missing chunk on both grids.
	var missing := Vector2i.ZERO
	var edited := Vector2i(-1, -1)
	var eye := Vector2(8, 8)
	assert(floor_node._chunk_distance(edited, eye, 101) < Floor.SMALL_SWITCH_M + 1.0)
	assert(floor_node._chunk_distance(missing, eye, 101) > Floor.REDUCED_M)
	assert(floor_node._next_chunk({missing: 0, edited: 1}, eye, 0) == edited)
	assert(heights.reads == 2)
	assert(not floor_node._needs_full(edited, eye, 101))
	assert(floor_node._needs_full(edited, Vector2.ZERO, 101))
	var reads := heights.reads
	assert(floor_node._needs_full(edited, Vector2.ZERO, 101))
	assert(heights.reads == reads)
	# A local block may still be on its third write after 100 edits elsewhere.
	floor_node._biome_installed = 1
	floor_node._stamp = 101
	floor_node._far[edited] = {"revision": 100, "soil_generation": 2, "biome": 7}
	chunk.soil_generation = 2
	floor_node._check_biome(100)
	assert(chunk.stale_cover and floor_node._far[edited].paint == 101)
	floor_node._stamp = 2
	floor_node._far[edited] = {"revision": 1, "node": null, "land": null, "water": null}
	assert(floor_node._next_far({missing: 0.0, edited: 50.0}) == edited)
	var staged := {"revision": 2, "progress": 0, "node": null, "outgoing": null, "land": null, "water": null}
	floor_node._far[edited] = staged
	floor_node._paint_pending = true
	floor_node._advance_fades()
	assert(staged.progress == 0)
	floor_node._paint_pending = false
	floor_node._advance_fades()
	assert(staged.progress == 1)
	staged.progress = 0
	floor_node._paint_pending = true
	floor_node._stamp = 3
	floor_node._advance_fades()
	assert(staged.progress == 1)
	floor_node.rebuild_from_simulation_state()
	assert(floor_node._far.is_empty() and floor_node._stamp == -1)
	assert(floor_node._child_progress(parent, true) == Vector4.ZERO)
	heights.free()
	floor_node.free()
	quit()
