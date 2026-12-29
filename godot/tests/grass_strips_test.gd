# SPDX-License-Identifier: GPL-3.0-or-later

## Packed grass strips keep each world cell in the view wedge exactly once.
extends SceneTree

const Grass := preload("res://scripts/renderers/grass.gd")

func _initialize() -> void:
	var grass := Grass.new()
	var draw := MultiMeshInstance3D.new()
	draw.material_override = ShaderMaterial.new()
	draw.material_override.shader = Grass.GRASS_SHADER
	grass._draws.append(draw)
	grass._bindings.append({})
	var center := Vector2(-1.3, 0.1)
	for turn in 16:
		var forward := Vector2.RIGHT.rotated(turn * PI / 8.0)
		grass._across = 0 if absf(forward.y) >= absf(forward.x) else 1
		grass._sides[0] = forward.rotated(-0.7)
		grass._sides[1] = forward.rotated(0.7)
		for height in [2, 75]:
			var low := Vector2i(-40, -36)
			var high := low + Vector2i(79, height)
			var count := grass._bind_strips(0, low, high, center, 0.8)
			var cells := {}
			var bindings: Dictionary = grass._bindings[0]
			for i in count:
				var strip: Vector4i = bindings.strip3 if i >= bindings.strip3.w else (
					bindings.strip2 if i >= bindings.strip2.w else (
					bindings.strip1 if i >= bindings.strip1.w else bindings.strip0))
				var offset := i - strip.w
				var cell := Vector2i(strip.x + offset % strip.z, strip.y + offset / strip.z)
				assert(Rect2i(low, high - low).has_point(cell) and not cells.has(cell))
				cells[cell] = true
			for x in range(low.x, high.x):
				for y in range(low.y, high.y):
					var delta := Vector2(x, y) * 0.8 - center
					if delta.dot(grass._sides[0]) >= -6.0 and delta.dot(grass._sides[1]) >= -6.0:
						assert(cells.has(Vector2i(x, y)))
	draw.free()
	grass.free()
	quit()
