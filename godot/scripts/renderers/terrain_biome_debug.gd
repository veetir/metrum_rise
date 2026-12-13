# SPDX-License-Identifier: GPL-3.0-or-later

## Publishes the world's biome map (`VEG-41`) as the `terrain_biome_debug_map` /
## `terrain_biome_debug_bounds` shader globals while the terrain debug view `biome` (15) is on.
##
## The map is one class id byte per terrain sample (about 5.3 MB on the shipped Kuopio), so it is
## uploaded only when the view is selected or the map's revision moves while it is shown, and
## released when the view is turned off.
extends RefCounted

const BIOME_VIEW := 15
const MAP := &"terrain_biome_debug_map"
const BOUNDS := &"terrain_biome_debug_bounds"

var _texture: ImageTexture
var _revision := -1

## Uploads or releases the map to match the current `terrain_visual` mode.
func sync(simulation_node: Node) -> void:
	if MetrumDebug.visual_mode_index("terrain_visual") != BIOME_VIEW:
		_release()
		return
	var revision := int(simulation_node.get_biome_map_revision())
	if _texture != null and revision == _revision:
		return
	var map: Dictionary = simulation_node.get_biome_debug_map()
	var width := int(map.get("width", 0))
	var height := int(map.get("height", 0))
	var data: PackedByteArray = map.get("data", PackedByteArray())
	if width <= 0 or height <= 0 or data.size() != width * height:
		_release()
		return
	var image := Image.create_from_data(width, height, false, Image.FORMAT_R8, data)
	_texture = ImageTexture.create_from_image(image)
	_revision = int(map.get("revision", revision))
	RenderingServer.global_shader_parameter_set(MAP, _texture)
	RenderingServer.global_shader_parameter_set(BOUNDS, map.get("bounds", Vector4.ZERO))

func _release() -> void:
	if _texture == null:
		return
	_texture = null
	_revision = -1
	RenderingServer.global_shader_parameter_set(BOUNDS, Vector4.ZERO)
