# SPDX-License-Identifier: GPL-3.0-or-later

## Exports the forest floor's reduced models, as the game builds them, for the vegetation
## repository's floor impostor bake (tools/bake_floor_impostors.py there). One argument: the JSON
## file to write. Runs with Godot's headless dummy renderer; no gameplay scene.
extends SceneTree

const Species = preload("res://scripts/renderers/tree_species.gd")
const Floor = preload("res://scripts/renderers/understory_floor.gd")
const Measure = preload("res://tests/vegetation_lod_measure.gd")
const VegetationPack := preload("res://scripts/renderers/vegetation_pack.gd")

func _initialize() -> void:
	if not VegetationPack.available():
		printerr("FAIL %s: set METRUM_VEGETATION_PACK to a pack folder" % VegetationPack.refusal())
		quit(1)
		return
	var args := OS.get_cmdline_user_args()
	if args.size() != 1:
		quit(2)
		return
	var file := FileAccess.open(args[0], FileAccess.WRITE)
	if file == null:
		quit(3)
		return
	file.store_string(source_json())
	quit()

## Every impostor model's reduced mesh, in layer order; its exact bytes are the bake's source
## digest, so the game can tell a stale floor bake.
static func source_json() -> String:
	var models := []
	for name in Floor.impostor_models():
		var mesh := floor_mesh(name + "_lod1")
		var data := Measure.export_mesh(mesh, -1, 0, 1)
		# The opaque floor material's atlas is generated with mipmaps at run time and has no file
		# of its own: name the pack file it came from.
		for surface: Dictionary in data.surfaces:
			if surface.get("parameters", {}).has("texture_albedo"):
				surface.shader = "floor_opaque"
				surface.parameters = {"texture_albedo": "pack://understory/understory_albedo.png"}
		data["model"] = name
		models.append(data)
	return JSON.stringify(models, "", true, true)

## The floor model as understory_floor.gd builds it, without its floor's fade bands.
static func floor_mesh(name: String) -> ArrayMesh:
	if Floor.CARD_FORMS.has(name.get_slice("_", 0)):
		return Species._authored_mesh(Species.UNDERSTORY_MODEL_DIR, "understory.json", name,
			Species.SHRUB_SWAY_PER_M)
	return Species._understory_opaque(name)
