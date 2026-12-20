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
	floor_node._drop(Vector2i(-1, -1))
	assert(floor_node._child_masks(parent) == Vector2i.ZERO)
	floor_node.free()
	quit()
