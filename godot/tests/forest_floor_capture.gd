# SPDX-License-Identifier: GPL-3.0-or-later

## Forest floor stills on the bootstrap Kuopio world; never reads a player save.
## Finds dense and sparse stands from the game's own stand cover, then shoots each from the
## ground, 25 m and 60 m at noon, plus a close look down. METRUM_FOREST_CAPTURE_DIR is the output
## folder (absolute); METRUM_FOREST_ONLY, if set, a comma list of spot names to shoot.
extends SceneTree

const SPOTS_PER_KIND := 3
const SCAN_CENTRES: Array[Vector2] = [
	Vector2(-2500, -2500), Vector2(2500, -2500), Vector2(-2500, 2500), Vector2(2500, 2500),
	Vector2(-4500, 0), Vector2(4500, 0), Vector2(0, -4500), Vector2(0, 4500),
]

var _scene: Node3D
var _sim: Node
var _camera: Camera3D

func _initialize() -> void:
	call_deferred("_run")

func _run() -> void:
	var output := OS.get_environment("METRUM_FOREST_CAPTURE_DIR")
	if output.is_empty():
		push_error("METRUM_FOREST_CAPTURE_DIR is not set")
		quit(1)
		return
	DirAccess.make_dir_recursive_absolute(output)
	_scene = load("res://scenes/Main.tscn").instantiate()
	_scene.set_script(null)
	root.add_child(_scene)
	current_scene = _scene
	await process_frame
	_sim = _scene.get_node("SimulationNode")
	var manager: Node = _scene.get_node("InputManager")
	if not manager.menu_load_world_definition(ProjectSettings.globalize_path(
			"res://bootstrap/worlds/kuopio_18432m_8m.sqlite")):
		push_error("Could not load Kuopio")
		quit(1)
		return
	manager.set_simulation_speed(0.0)
	manager.set_process(false)
	manager.set_process_input(false)
	manager.set_process_unhandled_input(false)
	_scene.get_node("CameraNode").set_process(false)
	_scene.get_node("CameraNode").set_process_input(false)
	_camera = Camera3D.new()
	_scene.add_child(_camera)
	_camera.far = 3000.0
	_camera.current = true
	for child in _scene.get_children():
		if child is CanvasLayer:
			child.visible = false
	_scene.get_node("SceneLighting").pin_hour_of_day(12.0)
	root.set_disable_input(true)
	root.size = Vector2i(1440, 900)
	var spots := _find_spots()
	print("FOREST spots: ", spots)
	var only := OS.get_environment("METRUM_FOREST_ONLY").split(",", false)
	for spot: Dictionary in spots:
		if not only.is_empty() and not only.has(spot["name"]):
			continue
		var at: Vector2 = spot["at"]
		var ground: float = _sim.get_world_surface_height(at)
		var heading := Vector2(1, 0.35).normalized()
		var views := {
			"close": [1.6, 4.0, -0.2],
			"ground": [2.2, 18.0, -0.6],
			"25m": [25.0, 45.0, 0.0],
			"60m": [60.0, 90.0, 0.0],
		}
		for view: String in views:
			var spec: Array = views[view]
			var eye := at - heading * float(spec[1]) * 0.5
			var target := at + heading * float(spec[1]) * 0.5
			_camera.global_position = Vector3(eye.x, _sim.get_world_surface_height(eye) + float(spec[0]), eye.y)
			_camera.look_at(Vector3(target.x, _sim.get_world_surface_height(target) + float(spec[2]), target.y))
			for i in 240:
				await process_frame
			var image := root.get_texture().get_image()
			var path := output.path_join("%s_%s.png" % [spot["name"], view])
			image.save_png(path)
			print("FOREST saved ", path, " ground=", ground)
	quit(0)

# The densest and the sparsest-but-wooded texels of the scan squares, a few of each, apart.
func _find_spots() -> Array:
	var dense: Array = []
	var sparse: Array = []
	for centre in SCAN_CENTRES:
		var grid: Dictionary = _sim.get_vegetation_stand_cover(centre - Vector2(512, 512), 1024.0)
		if grid.is_empty():
			continue
		var width := int(grid["width"])
		var bytes: PackedByteArray = grid["bytes"]
		var bounds: Vector4 = grid["world_bounds"]
		var texel := bounds.z / float(width)
		var best := -1
		var mid := -1
		for i in range(0, bytes.size(), 7):
			if best < 0 or bytes[i] > bytes[best]:
				best = i
			if bytes[i] > 14 and bytes[i] < 24 and mid < 0:
				mid = i
		for pick in [[best, dense], [mid, sparse]]:
			var i: int = pick[0]
			if i < 0:
				continue
			var at := Vector2(bounds.x + (float(i % width) + 0.5) * texel, bounds.y + (float(i / width) + 0.5) * texel)
			(pick[1] as Array).append({"at": at, "stand": bytes[i]})
	var spots: Array = []
	dense.sort_custom(func(a, b): return a["stand"] > b["stand"])
	for n in mini(SPOTS_PER_KIND, dense.size()):
		spots.append({"name": "dense%d" % n, "at": dense[n]["at"], "stand": dense[n]["stand"]})
	for n in mini(SPOTS_PER_KIND, sparse.size()):
		spots.append({"name": "sparse%d" % n, "at": sparse[n]["at"], "stand": sparse[n]["stand"]})
	return spots
