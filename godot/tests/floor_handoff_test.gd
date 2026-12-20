# SPDX-License-Identifier: GPL-3.0-or-later

## Far cards yield only to published land and water levels, including negative keys.
extends SceneTree

const Floor := preload("res://scripts/renderers/understory_floor.gd")

func _initialize() -> void:
	var floor_node := Floor.new()
	var parent := Vector2i(-1, -1)
	assert(Floor.FAR_CHUNK_M == 4 * Floor.CHUNK_M)
	assert(floor_node._child_masks(parent) == Vector2i.ZERO)
	var chunk := Floor.Chunk.new()
	floor_node._chunks[Vector2i(-1, -1)] = chunk
	assert(floor_node._child_masks(parent) == Vector2i(0, 32768))
	chunk.individuals = true
	assert(floor_node._child_masks(parent) == Vector2i(32768, 32768))
	# A stale draw stays live and precedes a closer missing chunk on both grids.
	var missing := Vector2i.ZERO
	var edited := Vector2i(-1, -1)
	var eye := Vector2(8, 8)
	assert(floor_node._next_chunk({missing: 0, edited: 1}, eye, 0) == edited)
	floor_node._stamp = 2
	floor_node._far[edited] = {"revision": 1, "node": null, "land": null, "water": null}
	assert(floor_node._next_far({missing: 0.0, edited: 50.0}) == edited)
	floor_node.rebuild_from_simulation_state()
	assert(floor_node._far.is_empty() and floor_node._stamp == -1)
	assert(floor_node._child_masks(parent) == Vector2i.ZERO)
	floor_node.free()
	quit()
