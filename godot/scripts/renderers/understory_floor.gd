# SPDX-License-Identifier: GPL-3.0-or-later

## The forest floor around the camera: seamless 12 m tiles of 3D ground cover
## (tools/understory_tiles.py, one file per floor set in the vegetation pack's understory/tiles)
## stamped over CHUNK_M chunks wherever the biome map has forest floor and trees stand.
##
## Each chunk reads its ground once (get_floor_ground: heights and where wild cover may grow, off
## roads, paving, pads, fields and water), the biome grid (get_biome_grid, 8 m texels) and the
## crown cover (get_vegetation_stand_cover). A plant stands where its own set is the biome's
## (sampled with a jitter of a few metres, so set borders interleave instead of following the
## texels), the ground is open and the stand is closed enough (a ramp, so the floor frays into
## meadow). Each 12 m cell picks a tile variant, a quarter turn and a mirror from a hash.
## The shore's water forms (WATER_FORMS) stand instead in shallow water by a lakeshore, at the
## depth get_floor_ground reads (_water_height).
##
## Levels: each plant draws its full model out to its own switch distance (_switch_m: SMALL_SWITCH_M
## for the low cover, LARGE_SWITCH_M for rocks and logs) and its reduced model beyond, handing over
## plant by plant over SWITCH_BAND_M (floor_fade.gdshaderinc). Past IMPOSTOR_SWITCH_M a plant with
## a baked impostor
## (impostor_models; the vegetation pack's impostors/floor_impostors.json) draws that instead, one
## quad, handing over the same way. Past PATCH_SWITCH_M the plants give way to patches
## (patch_layouts): PATCH_M squares cut from the tiles, each baked as one impostor
## (impostors/floor_patches.json), scattered PATCH_STEP_M apart at any turn and overlapping by
## their ragged edges (floor_impostor.gdshaderinc) over FAR_CHUNK_M chunks out to
## PATCH_END_M, where they dissolve by their distance from the camera into the ground the terrain
## draws (understory_ground). Rocks and logs keep their reduced model to REDUCED_M, and the duff
## thins out over FLOOR_FADE_M. Without a patch bake the plants' impostors last to FLOOR_FADE_M.
## A chunk carries the levels its plants can show from its nearest point (its band), so a chunk
## that straddles a switch carries both and the shader keeps one per plant. A level that ends at a
## set distance (_level_end_m) draws per 12 m tile, each hidden by its visibility range once all
## its plants lie past the end, so the full models drawn follow the switch's disc rather than the
## chunks that touch it. Near and far chunks build incrementally from one queue, nearest first,
## BUILD_BUDGET_US per frame (CATCH_UP_BUDGET_US while plants inside the patch switch are
## missing). Above their range the chunks hide rather than go, so a zoom back in shows them at
## once. The grass thins under the floor through the cover mask (grass.gdshader understory_mask).
extends Node3D

const TreeSpecies := preload("res://scripts/renderers/tree_species.gd")
const VegetationPack := preload("res://scripts/renderers/vegetation_pack.gd")
# Relative to the vegetation pack's vegetation/ folder.
const TILE_DIR := "understory/tiles/"
const CARD_FORMS := ["bilberry", "fern", "lingonberry", "heather", "crowberry", "bogberry",
	"labrador", "gale", "willow"]
# Opaque forms large enough to be worth a shadow, in the full ring only.
const SHADOW_FORMS := ["bedrock", "rock", "log"]
# Forms that lie along the ground and tilt with its slope. A slab set level on a hillside sank
# its uphill half and lifted its downhill edge, showing the dark skirt meant to stay buried; a
# low mat (lichen, moss, litter, duff) set level sank its uphill half the same way, leaving pale
# ovals over bare ground on every hillside. Sphagnum stays level for its pools.
const LIES_FLAT := ["bedrock", "log", "lichen", "moss", "drymoss", "litter", "duff"]
# Forms that grow in the shore's shallow water, not on land (VEG-47): they stand only where the
# floor ground's water depth lies within WATER_DEPTH_M, in the shore set's tiles, and keep off
# land. A floating form (SURFACE_FORMS) stands at the water's surface, the others on its bed.
const WATER_FORMS := ["lily", "reed"]
const SURFACE_FORMS := ["lily"]
const WATER_DEPTH_M := Vector2(0.05, 1.2)
# A floating form's height over the water the game draws: get_floor_ground's water_level is the
# surface's level, and water.gdshader draws it WATER_SURFACE_LIFT_M above that (its constant of
# the name). A pad has no thickness, so at the level itself it lay under the drawn surface and the
# water drew over it near the camera. It floats FLOAT_M over the drawn surface, at every level
# (the impostor lies in the plane through it, floor_impostor.gdshaderinc), except SUNK_SHARE of
# the pads, which lie SUNK_M under it, as some leaves of a real lake do, and show through the
# water as a darker layer.
const WATER_SURFACE_LIFT_M := 0.05
const FLOAT_M := 0.025
const SUNK_SHARE := 0.2
const SUNK_M := 0.04
# Forms that bend in the wind as the grass does (vegetation_wind.gdshaderinc floor_wind_bend), by
# their model name less its index: the lakeshore's upright plants. The heath's dwarf shrubs are
# stiff woody mats a hand high, which a grass's bend would move by under a centimetre; the
# forest floor's bilberry and fern sway already through their card material
# (TreeSpecies.SHRUB_SWAY_PER_M). Lilies float and keep still.
const SWAY_FORMS := ["shore_reed", "shore_sedge", "shore_meadowsweet", "shore_gale",
	"shore_willow", "shore_green", "reed"]
# Biome ids (biome.rs) for the shore's water: water within SHORE_REACH_TEXELS biome texels
# (8 m each) of lakeshore takes the lakeshore set's water forms.
const WATER_BIOME := 11
const LAKESHORE_BIOME := 7
const SHORE_REACH_TEXELS := 2
# The span, either side, over which a lying form reads the ground's slope.
const TILT_REACH_M := 1.5
# Biome id (biome.rs) to floor set: the ground looks (VEG-45, terrain.md "Ground looks"). Forest
# floor: mesic, herb-rich, spruce mire, pine mire (a wet bog of sphagnum and dwarf shrubs, never
# lichen) and clearcut. Rock heath: dry heath and esker, and rocky forest with the same plants
# and its bedrock. Shore: lakeshore, and water: a water texel is water where its 8 m sample is,
# so the bank above the drawn waterline inside it is dry land, which grew nothing and showed the
# terrain's bare grass as stepped squares beside the water. Land forms keep to open (dry) points,
# so only that rim grows the shore. Every other class (open mire, meadow) is grass and grows no
# floor. The sets no look uses (herb_rich, spruce_mire, pine_mire) stay loaded from the
# pack until one does.
# terrain_surface.gdshaderinc understory_set matches.
const BIOME_SETS := {
	0: "mesic", 1: "mesic", 2: "dry_heath", 3: "rocky", 4: "mesic", 5: "mesic",
	7: "lakeshore", 9: "dry_heath", 10: "mesic", 11: "lakeshore",
}
const SET_NAMES := ["mesic", "dry_heath", "rocky", "spruce_mire", "pine_mire", "herb_rich", "lakeshore"]
# Sets of open-canopy site types: heath, rock, open bog and shore stay what they are under a few
# trees or none, so they grow wherever their biome is, without the crown cover ramp the
# closed-stand sets take (terrain_surface.gdshaderinc understory_open_canopy matches).
const OPEN_CANOPY_SETS := ["dry_heath", "rocky", "pine_mire", "lakeshore"]
# A whole number of the 12 m tiles. Small, so the full models' share of a chunk that straddles
# the small switch stays small.
const CHUNK_M := 24.0
const GROUND_STEP_M := 1.0
# Switch distances from full to reduced models, scaled by size as plant LOD is (a fern switches
# near, a boulder far): the hand-high cover at SMALL_SWITCH_M, rocks and logs at LARGE_SWITCH_M.
const SMALL_SWITCH_M := 12.0
const LARGE_SWITCH_M := 36.0
const SWITCH_BAND_M := 3.0
# Past this a plant with an impostor draws it instead of its reduced model.
const IMPOSTOR_SWITCH_M := 24.0
const IMPOSTOR_KEY := "@impostor"
# A water form's impostor past the patch switch: no patch carries the water's plants (the patch
# bake lays a set's land plants), so a lily or reed keeps its impostor to the ring's end, drawn
# with a material that fades at FLOOR_FADE_M instead of at the patch switch.
const WATER_IMPOSTOR_KEY := "@water_impostor"
const IMPOSTOR_FILE := "impostors/floor_impostors.json"
# Past this a plant gives way to its patch (rocks and logs excepted), handing over by distance
# over the PATCH_BAND_M before it.
const PATCH_SWITCH_M := 40.0
const PATCH_BAND_M := 8.0
# A patch: a PATCH_M square of a tile's plants. PATCHES_PER_SET squares of each set, at
# PATCH_SQUARES of the tile's 4 x 4 (row-major from the tile's -x, -z corner), from its tiles in
# turn: spread over the tiles so the patches differ.
const PATCH_M := 3.0
# Patches stand PATCH_STEP_M apart, each moved up to PATCH_JITTER of that from its cell's centre
# and turned by any angle, so the rounded squares the shader keeps of them overlap without a
# lattice. On a PATCH_M grid at quarter turns the squares met edge to edge, and the six squares
# of a set repeated as a visible grid. A whole number of steps a FAR_CHUNK_M.
const PATCH_STEP_M := 2.0
const PATCH_JITTER := 0.3
# The most slope length one patch covers in its cell, and the most patches a cell lays (a grade
# of about 2.7 needs three): see _place_patch.
const PATCH_SLOPE_SHARE_M := 2.5
const PATCH_SLOPE_MOST := 3
const PATCHES_PER_SET := 6
const PATCH_SQUARES := [5, 10, 3, 12, 6, 9]
# Where the patches dissolve, as the scatter of a scanned-forest renderer draws its sub-2 m plants
# to 220 m plus 130 m per metre of height, the last fifth dissolving: the floor's patches stand
# under 0.4 m.
const PATCH_END_M := Vector2(216.0, 270.0)
const FAR_CHUNK_M := 96.0
const FAR_STEP_M := 1.5
const PATCH_FILE := "impostors/floor_patches.json"
# Chunk bands: a chunk whose nearest point lies beyond a switch draws no level that ends there.
const BANDS_M := [SMALL_SWITCH_M, IMPOSTOR_SWITCH_M, LARGE_SWITCH_M, PATCH_SWITCH_M]
const REDUCED_M := 90.0
# The band over which the plants and the duff thin out by their distance from the camera, ending
# inside REDUCED_M, so the ring ends in a fray rather than the chunks' straight sides
# (floor_fade.gdshaderinc).
const FLOOR_FADE_M := Vector2(74.0, 88.0)
const BUILD_BUDGET_US := 3000
const CATCH_UP_BUDGET_US := 9000
# The crown cover's ramp, 0 to 1 of the 40 m average, over which the floor fades in.
const STAND_RAMP := Vector2(0.015, 0.07)
const BORDER_JITTER_M := 3.5
const MASK_TEXEL_M := 1.0
# Duff colours, linear, per set: near (mottled between dark and light) and far (the carpet's lit
# mean, which the reduced plants leave showing through).
const DUFF := {
	"mesic": [Color(0.026, 0.012, 0.006), Color(0.123, 0.067, 0.031), Color(0.05, 0.07, 0.025)],
	# Rock heath: pale grey-tan sand and litter between the lichen. The far colour is what the
	# patches draw (VEG-46, 2026-12-16): their baked albedo, 0.20 0.20 0.12 seen from 150 m, times
	# the sun their plants' normals take, 0.83 of a level ground's at noon, at any turn. The
	# tiles' own mean albedo, 0.38, is about twice that and drew the ground past them near white.
	"dry_heath": [Color(0.14, 0.12, 0.08), Color(0.34, 0.3, 0.21), Color(0.17, 0.166, 0.099)],
	"rocky": [Color(0.12, 0.1, 0.07), Color(0.3, 0.27, 0.19), Color(0.163, 0.157, 0.093)],
	"spruce_mire": [Color(0.012, 0.008, 0.005), Color(0.05, 0.035, 0.02), Color(0.10, 0.15, 0.028)],
	"pine_mire": [Color(0.018, 0.012, 0.006), Color(0.075, 0.054, 0.02), Color(0.122, 0.168, 0.044)],
	"herb_rich": [Color(0.022, 0.012, 0.006), Color(0.103, 0.058, 0.023), Color(0.044, 0.073, 0.016)],
	"lakeshore": [Color(0.023, 0.018, 0.009), Color(0.112, 0.086, 0.041), Color(0.047, 0.069, 0.017)],
}
const FAR_BAND_M := Vector2(15.0, 45.0)

class Chunk:
	var key: Vector2i
	var level := -1
	var node: Node3D
	## Cover per GROUND_STEP_M lattice point, 0 to 255, for the grass mask.
	var cover: PackedByteArray
	## get_floor_revision over the chunk when its build began.
	var ground_revision := 0

## Per set: Array of tiles, each a Dictionary of PackedArrays (model, x, z, yaw, size).
var _sets := {}
var _models: PackedStringArray = []
# Per model index, 1 for a form that lies along the ground (LIES_FLAT) rather than stands up.
var _lies_flat := PackedByteArray()
# Per model index: 0 for a land form, 1 for a water form on the bed, 2 for one at the surface.
var _water_form := PackedByteArray()
# Per mesh name, its height when it sways (SWAY_FORMS), else 0 (_sway_height); per model index,
# its reduced model's, which its impostor bends by, or -1 until asked (_impostor_sway).
var _sway_heights := {}
var _impostor_sways := PackedFloat32Array()
# Whether the near chunks show (the camera is under REDUCED_M) and the far ones (under
# PATCH_END_M); hidden, they are kept for the camera's return.
var _near_shown := true
var _far_shown := true
# Per band, per model index, its level keys (_band_keys).
var _keys_by_band: Array = []
var _meshes := {}
var _chunks := {}
var _building: Dictionary = {}
var _sim: Node
var _terrain: Node
var _materials := {}
## Impostor array layer per floor model; empty when the pack has no floor bake.
var _impostor_layers := {}
var _impostor_material: ShaderMaterial
var _water_impostor_material: ShaderMaterial
var _impostor_quad: QuadMesh
## Patch array layers per floor set; empty when the pack has no patch bake.
var _patch_sets := {}
var _patch_material: ShaderMaterial
var _patch_quad: QuadMesh
## The floor seen from above per set, for the terrain (global understory_ground).
var _ground: Texture2DArray
## Far chunks by key: {"node": MultiMeshInstance3D or null, "revision": biome revision built at}.
var _far := {}
var _far_building: Dictionary = {}
var _mask_origin := Vector2(INF, INF)
var _mask_texture: ImageTexture
var _mask_dirty := false
## Per-frame build time; METRUM_UNDERSTORY_BUDGET_US raises it for stills.
var _budget_us := BUILD_BUDGET_US
# This frame's budget: _budget_us, or the catch-up budget (_process).
var _frame_budget_us := BUILD_BUDGET_US
var _biome_revision := -1
# get_land_cover_epoch when the chunks were last checked against their ground.
var _land_cover_epoch := -1
var _debug := not OS.get_environment("METRUM_UNDERSTORY_DEBUG").is_empty()
## Debug counters.
var chunks_built := 0
var instances_drawn := 0

func _ready() -> void:
	_sim = get_parent().get_node_or_null("SimulationNode")
	_terrain = get_parent().get_node_or_null("Terrain")
	if _debug:
		print("UNDERSTORY floor ready: sim %s" % [_sim != null])
	var budget := OS.get_environment("METRUM_UNDERSTORY_BUDGET_US")
	if budget.is_valid_int():
		_budget_us = int(budget)
	for set_name in SET_NAMES:
		var data = VegetationPack.json(TILE_DIR + set_name + ".json")
		if data == null:
			push_error("Understory floor: tile set %s did not load" % set_name)
			continue
		_sets[set_name] = _pack_tiles(data)
	_load_impostors()
	_load_patches()

## The floor models that become impostors past IMPOSTOR_SWITCH_M: every model a tile set places,
## less the rocks and logs (which keep their reduced model to the ring's end), sorted; an impostor
## layer per model in this order. Reads the pack's tiles.
static func impostor_models() -> PackedStringArray:
	var names := {}
	for set_name in SET_NAMES:
		var data = VegetationPack.json(TILE_DIR + set_name + ".json")
		if data == null:
			continue
		for tile: Dictionary in data["tiles"]:
			for p: Dictionary in tile["placements"]:
				names[p["name"]] = true
	var models := PackedStringArray()
	for name: String in names:
		if not SHADOW_FORMS.has(name.get_slice("_", 0)):
			models.append(name)
	models.sort()
	return models

## The floor's patches, PATCHES_PER_SET per set in SET_NAMES order, an impostor layer each in this
## order: {"name", "set", "placements": [{"name", "x", "z", "yaw", "size"}]}, positions relative to
## the patch's centre in world axes. A patch takes the plants whose foot lies in its square, less
## the rocks and logs. Reads the pack's tiles.
static func patch_layouts() -> Array:
	var layouts := []
	for set_name in SET_NAMES:
		var data = VegetationPack.json(TILE_DIR + set_name + ".json")
		if data == null:
			continue
		var tiles: Array = data["tiles"]
		for k in PATCHES_PER_SET:
			var square: int = PATCH_SQUARES[k]
			var lo := Vector2(square % 4, square / 4) * PATCH_M - Vector2.ONE * 6.0
			var centre := lo + Vector2.ONE * PATCH_M * 0.5
			var placements := []
			for p: Dictionary in (tiles[k % tiles.size()] as Dictionary)["placements"]:
				var name: String = p["name"]
				# Blender plane (x, y) to world (x, -y), as _pack_tiles.
				var xz := Vector2(float(p["x"]), -float(p["y"]))
				if SHADOW_FORMS.has(name.get_slice("_", 0)) or xz.x < lo.x or xz.y < lo.y \
						or xz.x >= lo.x + PATCH_M or xz.y >= lo.y + PATCH_M:
					continue
				placements.append({"name": name, "x": xz.x - centre.x, "z": xz.y - centre.y,
					"yaw": float(p["yaw"]), "size": float(p["size"])})
			layouts.append({"name": "%s_%d" % [set_name, k], "set": set_name,
				"placements": placements})
	return layouts

func _pack_tiles(data: Dictionary) -> Array:
	var tiles := []
	for tile: Dictionary in data["tiles"]:
		var model := PackedInt32Array()
		var x := PackedFloat32Array()
		var z := PackedFloat32Array()
		var yaw := PackedFloat32Array()
		var size := PackedFloat32Array()
		var kept := PackedInt32Array()
		for p: Dictionary in tile["placements"]:
			var name: String = p["name"]
			var index := _models.find(name)
			if index < 0:
				index = _models.size()
				_models.append(name)
				_lies_flat.append(int(LIES_FLAT.has(name.get_slice("_", 0))))
				_water_form.append(_water_kind(name))
			if SHADOW_FORMS.has(name.get_slice("_", 0)) or _water_form[index] > 0:
				kept.append(model.size())
			model.append(index)
			# Blender plane (x, y) to world (x, -y).
			x.append(float(p["x"]))
			z.append(-float(p["y"]))
			yaw.append(float(p["yaw"]))
			size.append(float(p["size"]))
		# "kept": the placements of rocks, bedrock, logs and water forms, all a chunk past the
		# patches draws.
		tiles.append({"model": model, "x": x, "z": z, "yaw": yaw, "size": size, "kept": kept})
	return tiles

func _process(_delta: float) -> void:
	var camera := get_viewport().get_camera_3d()
	if _debug and Engine.get_process_frames() % 120 == 0:
		print("UNDERSTORY frame: camera %s sim %s sets %d chunks %d" % [camera != null, _sim != null, _sets.size(), _chunks.size()])
	if camera == null or _sim == null or _sets.is_empty():
		return
	# A biome edit (or a new world) restamps every chunk, nearest first.
	var revision := int(_sim.get_biome_map_revision())
	if revision != _biome_revision:
		_biome_revision = revision
		for key: Vector2i in _chunks.keys():
			(_chunks[key] as Chunk).level = -1
		_building = {}
		_far_building = {}
	_check_ground()
	var eye := Vector2(camera.global_position.x, camera.global_position.z)
	# The rings follow the ground under the camera; a camera high above sees no floor detail.
	var height := camera.global_position.y - float(_sim.get_world_surface_height(eye))
	var wanted := {}
	# Above the rings the chunks hide rather than go: a zoom back in over the same ground then
	# shows them at once and rebuilds only those whose band changed, each in place.
	_show_near(height < REDUCED_M)
	if height < REDUCED_M:
		var reach := ceili(REDUCED_M / CHUNK_M)
		var at := Vector2i(floori(eye.x / CHUNK_M), floori(eye.y / CHUNK_M))
		for dz in range(-reach, reach + 1):
			for dx in range(-reach, reach + 1):
				var key := at + Vector2i(dx, dz)
				var d := _chunk_distance(key, eye, height)
				if d < REDUCED_M:
					wanted[key] = _band(d)
	for key: Vector2i in _chunks.keys():
		if not wanted.has(key) and _near_shown:
			_drop(key)
	if not _building.is_empty() and wanted.get(_building["key"], -1) != _building["level"]:
		_building = {}
	var far_wanted := _far_wanted(eye, height)
	# Near chunks and far chunks share the budget nearest first. A near chunk past the patch
	# switch thins the grass for the patches, so the far chunk under it (whose nearest point is
	# no farther) lands first; the near queue first starved the far one, which left bare ground
	# past the plants for seconds after a zoom in.
	# While plants within the patch switch are missing (a zoom in, a jump), the floor takes
	# CATCH_UP_BUDGET_US a frame, then its steady budget for the rocks and the patches.
	var first := _next_chunk(wanted, eye, height)
	_frame_budget_us = maxi(_budget_us, CATCH_UP_BUDGET_US) if wanted.has(first) \
		and _chunk_distance(first, eye, height) < PATCH_SWITCH_M else _budget_us
	var started := Time.get_ticks_usec()
	while Time.get_ticks_usec() - started < _frame_budget_us:
		if _building.is_empty() and _far_building.is_empty():
			var next := _next_chunk(wanted, eye, height)
			var near_d := _chunk_distance(next, eye, height) if wanted.has(next) else INF
			var far_next := _next_far(far_wanted)
			var far_d: float = far_wanted.get(far_next, INF)
			if near_d == INF and far_d == INF:
				break
			if near_d <= far_d:
				_building = _begin(next, wanted[next])
			else:
				_far_building = _begin_far(far_next)
		if not _building.is_empty():
			if _step(_building, started):
				_finish(_building)
				_building = {}
		elif _step_far(_far_building, started):
			_finish_far(_far_building)
			_far_building = {}
	_update_mask(eye)

static func _band(d: float) -> int:
	var band := 0
	for limit: float in BANDS_M:
		if d >= limit:
			band += 1
	return band

# The plant's switch from full to reduced model.
static func _switch_m(name: String) -> float:
	return LARGE_SWITCH_M if SHADOW_FORMS.has(name.get_slice("_", 0)) else SMALL_SWITCH_M

# The levels a plant draws in a chunk of `band`: the full model while the chunk's nearest point
# lies inside its switch, the reduced one unless its impostor has taken over, and its impostor if
# it has one.
# _level_keys per model index for one band, built once: the stamp asks for every placement.
func _band_keys(band: int) -> Array:
	while _keys_by_band.size() <= band:
		_keys_by_band.append([])
	var keys: Array = _keys_by_band[band]
	if keys.size() != _models.size():
		keys.clear()
		for name in _models:
			keys.append(_level_keys(name, band))
	return keys

func _level_keys(name: String, band: int) -> Array:
	var keys := []
	var nearest: float = 0.0 if band == 0 else BANDS_M[band - 1]
	var form := name.get_slice("_", 0)
	var patched := not _patch_sets.is_empty()
	var water_kept := patched and WATER_FORMS.has(form) and _impostor_layers.has(name)
	if nearest >= PATCH_SWITCH_M and patched and not SHADOW_FORMS.has(form) and not water_kept:
		return keys
	if nearest < _switch_m(name):
		keys.append(name)
	var impostor := _impostor_layers.has(name)
	if not impostor or nearest < IMPOSTOR_SWITCH_M:
		keys.append(name + "_lod1")
	if impostor:
		keys.append(WATER_IMPOSTOR_KEY if water_kept else IMPOSTOR_KEY)
	return keys

# The floor bake's texture arrays, bounds and views; none when the pack has no floor bake.
func _load_impostors() -> void:
	if not FileAccess.file_exists(VegetationPack.path(IMPOSTOR_FILE)):
		return
	var metadata: Dictionary = VegetationPack.json(IMPOSTOR_FILE)
	var layers: Array = metadata["layers"]
	var material := ShaderMaterial.new()
	material.shader = preload("res://scripts/shaders/floor_impostor.gdshader")
	for channel in ["albedo", "normal"]:
		var images: Array[Image] = []
		for model: String in layers:
			images.append(VegetationPack.texture("impostors/floor_impostor_%s_%s.dds"
				% [model, channel]).get_image())
		var array := Texture2DArray.new()
		if array.create_from_images(images) != OK:
			push_error("Understory floor: the floor impostor %s array did not build" % channel)
			return
		material.set_shader_parameter(channel + "_atlas", array)
	# Row per layer: 64 view rectangles, the bounds centre and diameter, and the source material's
	# specular, roughness and backlight (floor_impostor.gdshader layer_data).
	var data := Image.create(66, layers.size(), false, Image.FORMAT_RGBAF)
	for row in layers.size():
		var model: Dictionary = metadata["models"][layers[row]]
		for view in 64:
			var rect: Array = model["frame_bounds"][view]
			data.set_pixel(view, row, Color(rect[0], rect[1], rect[2], rect[3]))
		var centre: Array = model["centre"]
		data.set_pixel(64, row, Color(centre[0], centre[1], centre[2], model["size"]))
		var cards := CARD_FORMS.has(String(layers[row]).get_slice("_", 0))
		data.set_pixel(65, row, Color(0.0, 1.0, 1.0) if cards else Color(0.5, 0.92, 0.0))
	material.set_shader_parameter("layer_data", ImageTexture.create_from_image(data))
	material.set_shader_parameter("floor_fade_in_m",
		Vector2(IMPOSTOR_SWITCH_M - SWITCH_BAND_M, IMPOSTOR_SWITCH_M))
	material.set_shader_parameter("floor_fade_m", FLOOR_FADE_M)
	_impostor_material = material
	# The shader places the quad's corners; the mesh's size only bounds the plants for culling.
	_impostor_quad = QuadMesh.new()
	_impostor_quad.size = Vector2(3.0, 3.0)
	for row in layers.size():
		_impostor_layers[layers[row]] = row

# The patch bake's texture arrays, bounds and views; none when the pack has no patch bake. With
# one, the plants' impostors end where the patches take over.
func _load_patches() -> void:
	if _impostor_material == null or not FileAccess.file_exists(VegetationPack.path(PATCH_FILE)):
		return
	var metadata: Dictionary = VegetationPack.json(PATCH_FILE)
	var layers: Array = metadata["layers"]
	var layouts := {}
	for layout: Dictionary in patch_layouts():
		layouts[layout["name"]] = layout
	var material := ShaderMaterial.new()
	material.shader = preload("res://scripts/shaders/floor_patch_impostor.gdshader")
	for channel in ["albedo", "normal"]:
		var images: Array[Image] = []
		for patch: String in layers:
			images.append(VegetationPack.texture("impostors/floor_patch_%s_%s.dds"
				% [patch, channel]).get_image())
		var array := Texture2DArray.new()
		if array.create_from_images(images) != OK:
			push_error("Understory floor: the floor patch %s array did not build" % channel)
			return
		material.set_shader_parameter(channel + "_atlas", array)
	var data := Image.create(66, layers.size(), false, Image.FORMAT_RGBAF)
	for row in layers.size():
		var patch: Dictionary = metadata["patches"][layers[row]]
		for view in 64:
			var rect: Array = patch["frame_bounds"][view]
			data.set_pixel(view, row, Color(rect[0], rect[1], rect[2], rect[3]))
		var centre: Array = patch["centre"]
		data.set_pixel(64, row, Color(centre[0], centre[1], centre[2], patch["size"]))
		# The response of its plants' materials (see _load_impostors), by their share of cards.
		var layout: Dictionary = layouts.get(layers[row], {})
		var placements: Array = layout.get("placements", [])
		var cards := 0.0
		for p: Dictionary in placements:
			if CARD_FORMS.has(String(p["name"]).get_slice("_", 0)):
				cards += 1.0
		var share := cards / maxf(placements.size(), 1.0)
		data.set_pixel(65, row, Color(0.5, 0.92, 0.0).lerp(Color(0.0, 1.0, 1.0), share))
		(_patch_sets.get_or_add(layout.get("set", ""), []) as Array).append(row)
	material.set_shader_parameter("layer_data", ImageTexture.create_from_image(data))
	# The patches are all in before the plants' impostors start to go, so every plant fades out
	# over its own patch and the hand-over frays plant by plant with no bare ground.
	material.set_shader_parameter("floor_fade_in_m", Vector2(PATCH_SWITCH_M - 2.0 * PATCH_BAND_M,
		PATCH_SWITCH_M - PATCH_BAND_M))
	material.set_shader_parameter("floor_fade_m", PATCH_END_M)
	# Patches reach past the near shadow cascades: they take the trees' shadows and, past them,
	# the canopy shade the trees' impostors take (tree_species.gd _apply_canopy_shading).
	var receive_end := TreeSpecies.SceneLightingConfig.shadow_max_distance_m() \
		- TreeSpecies.TREE_RECEIVE_MARGIN_M
	material.set_shader_parameter("tree_receive_begin_m", receive_end - TreeSpecies.TREE_RECEIVE_FADE_M)
	material.set_shader_parameter("tree_receive_end_m", receive_end)
	material.set_shader_parameter("canopy_shade",
		TreeSpecies.SceneLightingConfig.canopy_shade_strength())
	_patch_material = material
	_patch_quad = QuadMesh.new()
	_patch_quad.size = Vector2(4.0, 4.0)
	_water_impostor_material = _impostor_material.duplicate()
	_impostor_material.set_shader_parameter("floor_fade_m", Vector2(PATCH_SWITCH_M - PATCH_BAND_M,
		PATCH_SWITCH_M))
	# The ground under the floor, one layer per set (terrain_surface.gdshaderinc
	# understory_ground_detail).
	var grounds: Array[Image] = []
	for set_name: String in SET_NAMES:
		grounds.append(VegetationPack.texture("impostors/floor_ground_%s.dds" % set_name).get_image())
	_ground = Texture2DArray.new()
	if _ground.create_from_images(grounds) != OK:
		push_error("Understory floor: the floor ground array did not build")
		return
	RenderingServer.global_shader_parameter_set(&"understory_ground", _ground)

func _chunk_distance(key: Vector2i, eye: Vector2, height: float, size := CHUNK_M) -> float:
	var lo := Vector2(key) * size
	var nearest := eye.clamp(lo, lo + Vector2.ONE * size)
	return Vector2(nearest.distance_to(eye), maxf(height, 0.0)).length()

func _next_chunk(wanted: Dictionary, eye: Vector2, height: float) -> Vector2i:
	var best := Vector2i(1 << 30, 0)
	var best_d := INF
	for key: Vector2i in wanted:
		var chunk: Chunk = _chunks.get(key)
		if chunk != null and chunk.level == wanted[key]:
			continue
		var d := _chunk_distance(key, eye, height)
		if d < best_d:
			best_d = d
			best = key
	return best

# A road, pad, field, grading or vegetation edit moves the land cover epoch (O(1) to read). Then
# each chunk compares its ground's revision with the one it was built at, and one whose ground
# changed is rebuilt in place: its old draw stays until the new one replaces it. A build under
# way restarts, as its ground may have changed after it began.
func _check_ground() -> void:
	var epoch := int(_sim.get_land_cover_epoch())
	if epoch == _land_cover_epoch:
		return
	_land_cover_epoch = epoch
	_building = {}
	_far_building = {}
	for chunk: Chunk in _chunks.values():
		if chunk.ground_revision != _ground_revision(Vector2(chunk.key) * CHUNK_M, CHUNK_M):
			chunk.level = -1
	for key: Vector2i in _far:
		var entry: Dictionary = _far[key]
		if int(entry.get("ground", 0)) != _ground_revision(Vector2(key) * FAR_CHUNK_M, FAR_CHUNK_M):
			entry["revision"] = -1

# The floor revision of a chunk's square, padded by the reach of the stand ramp (a crown edit
# next door changes the stand inside) and the biome jitter.
func _ground_revision(origin: Vector2, size: float) -> int:
	var pad := BORDER_JITTER_M + 24.0
	return int(_sim.get_floor_revision(origin - Vector2.ONE * pad, size + 2.0 * pad))

func _show_near(shown: bool) -> void:
	if shown == _near_shown:
		return
	_near_shown = shown
	for chunk: Chunk in _chunks.values():
		if chunk.node != null:
			chunk.node.visible = shown
	_mask_dirty = true

func _drop(key: Vector2i) -> void:
	var chunk: Chunk = _chunks[key]
	if chunk.node != null:
		chunk.node.queue_free()
	_chunks.erase(key)
	_mask_dirty = true

# Reads the chunk's ground, biome and stand; the stamping then runs over its tiles in steps.
func _begin(key: Vector2i, level: int) -> Dictionary:
	var origin := Vector2(key) * CHUNK_M
	var ground: Dictionary = _sim.get_floor_ground(origin, CHUNK_M, GROUND_STEP_M)
	_drape(ground, origin)
	var pad := BORDER_JITTER_M + 8.0
	var biome: Dictionary = _sim.get_biome_grid(Rect2(origin - Vector2.ONE * pad,
		Vector2.ONE * (CHUNK_M + 2.0 * pad)))
	var stand: Dictionary = _sim.get_vegetation_stand_cover(origin, CHUNK_M)
	var n := int(ground.get("n", 0))
	var cover := PackedByteArray()
	cover.resize(n * n)
	var build := {"key": key, "level": level, "origin": origin, "ground": ground, "biome": biome,
		"stand": stand, "n": n, "cover": cover, "tile": 0, "transforms": {}, IMPOSTOR_KEY: [], WATER_IMPOSTOR_KEY: [],
		"ground_revision": _ground_revision(origin, CHUNK_M)}
	if n == 0 or biome.is_empty():
		build["tile"] = 1 << 20
		return build
	# The cover lattice first: open ground and stand ramp, for the grass mask and the duff.
	var open: PackedByteArray = ground["open"]
	build["open_share"] = _open_shares(biome)
	build["shore_water"] = _shore_water(biome)
	for j in n:
		for i in n:
			var xz := origin + Vector2(i, j) * GROUND_STEP_M
			var c := 0.0
			var set_name := _set_at(build, xz) if open[j * n + i] == 1 else ""
			if set_name != "":
				c = lerpf(_stand_ramp(build, xz), 1.0, _open_share(build, xz))
			cover[j * n + i] = int(c * 255.0)
	return build

# Puts the ground lattice on the ground as the terrain draws it. On ungraded ground the graded
# query answers the bilinear source over its cells, but the terrain draws triangles over cells of
# its patch's step, split on the diagonal its patch uses (terrain.gd drawn_ground); in a twisted
# cell the two part by up to a quarter of the twist, enough to bury a hand-high carpet in one
# triangle and float it over the other. A tile drawn by graded cells keeps the query's ground.
# O(n^2), one drawn_ground per patch the chunk meets.
func _drape(ground: Dictionary, origin: Vector2) -> void:
	if not ground.has("base") or _terrain == null or not _terrain.has_method("drawn_ground"):
		return
	var base: PackedFloat32Array = ground["base"]
	var first: Vector2i = ground["base_first"]
	var size: Vector2i = ground["base_size"]
	var cell: float = ground["cell_m"]
	var heights: PackedFloat32Array = ground["heights"]
	var n: int = ground["n"]
	var half: Vector2 = _terrain.terrain_world_size * 0.5
	var tile_samples := maxi(1, roundi(64.0 / cell))
	var draws := {}
	for j in n:
		for i in n:
			var xz := origin + Vector2(i, j) * GROUND_STEP_M
			var key: Vector2i = _terrain.patch_key_at(xz)
			if not draws.has(key):
				draws[key] = _terrain.drawn_ground(key)
			var draw: Dictionary = draws[key]
			var from_edge := xz + half
			var cells: bool = draw["cells"]
			if cells and (draw["graded"] as Array).has(Vector2i(floori(from_edge.x / 64.0), floori(from_edge.y / 64.0))):
				continue
			var g := from_edge / cell
			var fine := _bilinear(base, first, size, g, 1)
			var drawn := _triangle(base, first, size, g, clampi(int(draw["step"]), 1, tile_samples), cells)
			if is_nan(fine) or is_nan(drawn):
				continue
			heights[j * n + i] += drawn - fine
	ground["heights"] = heights

# The source at grid point `g` bilinear over cells of `step` samples; NAN outside the samples.
static func _bilinear(base: PackedFloat32Array, first: Vector2i, size: Vector2i, g: Vector2, step: int) -> float:
	var c := _corners(base, first, size, g, step)
	if c.is_empty():
		return NAN
	var f: Vector2 = c[4]
	return lerpf(lerpf(c[0], c[1], f.x), lerpf(c[2], c[3], f.x), f.y)

# The source at `g` on the triangles over cells of `step` samples: split on the (0, 0)-(1, 1)
# diagonal for graded cells, on (1, 0)-(0, 1) for a PlaneMesh.
static func _triangle(base: PackedFloat32Array, first: Vector2i, size: Vector2i, g: Vector2, step: int,
		cells: bool) -> float:
	var c := _corners(base, first, size, g, step)
	if c.is_empty():
		return NAN
	var f: Vector2 = c[4]
	if cells:
		return c[0] + f.x * (c[1] - c[0]) + f.y * (c[3] - c[1]) if f.x >= f.y \
			else c[0] + f.y * (c[2] - c[0]) + f.x * (c[3] - c[2])
	return c[0] + f.x * (c[1] - c[0]) + f.y * (c[2] - c[0]) if f.x + f.y <= 1.0 \
		else c[3] - (1.0 - f.x) * (c[3] - c[2]) - (1.0 - f.y) * (c[3] - c[1])

# The four corners (00, 10, 01, 11) of the `step`-sample cell around grid point `g` and the
# fraction in it; empty where the cell leaves the samples. Cells of a step start on the world's
# grid, whose index 0 is the world edge, as a patch's drawn cells do.
static func _corners(base: PackedFloat32Array, first: Vector2i, size: Vector2i, g: Vector2, step: int) -> Array:
	var cell := Vector2i(floori(g.x / step), floori(g.y / step)) * step
	var at := cell - first
	if at.x < 0 or at.y < 0 or at.x + step >= size.x or at.y + step >= size.y:
		return []
	var row := at.y * size.x
	var next := (at.y + step) * size.x
	return [base[row + at.x], base[row + at.x + step], base[next + at.x], base[next + at.x + step],
		(g - Vector2(cell)) / float(step)]

## Stamps tiles until the frame's budget runs out; true when the chunk is done.
func _step(build: Dictionary, started: int) -> bool:
	var per_side := int(CHUNK_M / 12.0)
	var total := per_side * per_side
	while build["tile"] < total:
		if Time.get_ticks_usec() - started >= _frame_budget_us:
			return false
		var t: int = build["tile"]
		build["tile"] = t + 1
		_stamp_tile(build, Vector2i(t % per_side, t / per_side))
	return true

func _stamp_tile(build: Dictionary, cell: Vector2i) -> void:
	var origin: Vector2 = build["origin"]
	var tile_m := 12.0
	var tile_lo := origin + Vector2(cell) * tile_m
	var tx := floori(tile_lo.x / tile_m)
	var tz := floori(tile_lo.y / tile_m)
	var tile_centre := tile_lo + Vector2.ONE * tile_m * 0.5
	# Which sets reach this tile: the jittered set at its corners and centre.
	var present := {}
	var shore_water := false
	for corner in [Vector2(0, 0), Vector2(1, 0), Vector2(0, 1), Vector2(1, 1), Vector2(0.5, 0.5)]:
		var s := _set_at(build, tile_lo + corner * tile_m)
		if s != "":
			present[s] = true
		if _water_set_at(build, tile_lo + corner * tile_m) != "":
			shore_water = true
	# A tile with no open ground holds no land plants: its land sets' walk is skipped, as the
	# open lakes (water grows the shore set on its dry rim) would otherwise walk every shore
	# placement only to reject it. O(tile lattice points).
	if not present.is_empty() and not _tile_has_open(build, tile_lo, tile_m):
		present.clear()
	if shore_water:
		present[BIOME_SETS[LAKESHORE_BIOME]] = true
	if present.is_empty():
		return
	var h := _hash(tx, tz)
	var turn := (h >> 4) % 4
	var mirror := ((h >> 6) & 1) == 1
	var band: int = build["level"]
	var transforms: Dictionary = build["transforms"]
	var c := cos(turn * PI / 2.0)
	var s_ := sin(turn * PI / 2.0)
	var band_keys := _band_keys(band)
	# Past the patch switch only rocks, bedrock, logs and water forms draw: walk just those.
	var only_kept: bool = band > 0 and BANDS_M[band - 1] >= PATCH_SWITCH_M and not _patch_sets.is_empty()
	for set_name: String in present:
		var tiles: Array = _sets.get(set_name, [])
		if tiles.is_empty():
			continue
		var tile: Dictionary = tiles[h % tiles.size()]
		var model: PackedInt32Array = tile["model"]
		var xs: PackedFloat32Array = tile["x"]
		var zs: PackedFloat32Array = tile["z"]
		var yaws: PackedFloat32Array = tile["yaw"]
		var sizes: PackedFloat32Array = tile["size"]
		var indices: PackedInt32Array = tile["kept"] if only_kept else PackedInt32Array()
		for n in (indices.size() if only_kept else model.size()):
			var i: int = indices[n] if only_kept else n
			var keys: Array = band_keys[model[i]]
			if keys.is_empty():
				continue
			var lx := xs[i]
			var yaw := yaws[i]
			if mirror:
				lx = -lx
				yaw = PI - yaw
			# local.rotated(-turn * PI / 2)
			var wx := lx * c + zs[i] * s_
			var wz := -lx * s_ + zs[i] * c
			var xz := tile_centre + Vector2(wx, wz)
			var y := 0.0
			var water: int = _water_form[model[i]]
			if water > 0:
				# A water form takes its tile's placements as they are, in shallow shore water.
				if _water_set_at(build, xz) != set_name:
					continue
				y = _water_height(build["ground"], build["origin"], GROUND_STEP_M, xz, water == 2)
				if is_nan(y):
					continue
			else:
				var cover := _cover_at(build, xz)
				if cover <= 0.0 or _random(xz) >= cover or _set_at(build, xz) != set_name:
					continue
				y = _height_at(build, xz)
			var basis := Basis(Vector3.UP, yaw + turn * PI / 2.0).scaled(Vector3.ONE * sizes[i])
			if _lies_flat[model[i]] == 1:
				basis = _ground_tilt(build, xz) * basis
			var at := Transform3D(basis, Vector3(xz.x, y, xz.y))
			for key: String in keys:
				# A level that ends at a set distance draws per tile, so it ends by tile (_finish).
				var group := key if _level_end_m(key) <= 0.0 else "%s#%d,%d" % [key, cell.x, cell.y]
				(transforms.get_or_add(group, []) as Array).append(at)
				if key == IMPOSTOR_KEY or key == WATER_IMPOSTOR_KEY:
					# A lying mat's impostor lies on the ground too (floor_impostor.gdshaderinc).
					# A floating pad's lies on the water (2), and an upright plant's bends (its
					# height in z).
					(build[key] as Array).append(Color(_impostor_layers[_models[model[i]]],
						2.0 if water == 2 else float(_lies_flat[model[i]]),
						_impostor_sway(model[i]), 0.0))

# Whether any lattice point of the tile at `lo`, `size` a side, is open ground.
static func _tile_has_open(build: Dictionary, lo: Vector2, size: float) -> bool:
	var n: int = build["n"]
	var open: PackedByteArray = build["ground"]["open"]
	var first := ((lo - (build["origin"] as Vector2)) / GROUND_STEP_M).round()
	var span := int(size / GROUND_STEP_M)
	for j in range(maxi(int(first.y), 0), mini(int(first.y) + span + 1, n)):
		for i in range(maxi(int(first.x), 0), mini(int(first.x) + span + 1, n)):
			if open[j * n + i] == 1:
				return true
	return false

# The camera distance past which a level keeps none of its plants (floor_fade.gdshaderinc): the
# full model's switch, and a reduced model's impostor switch; 0 for the levels that last to the
# ring's end.
func _level_end_m(key: String) -> float:
	if key == IMPOSTOR_KEY or key == WATER_IMPOSTOR_KEY:
		return 0.0
	if not key.ends_with("_lod1"):
		return _switch_m(key)
	return IMPOSTOR_SWITCH_M if _impostor_layers.has(key.trim_suffix("_lod1")) else 0.0

# The chunk's impostors: one MultiMesh over every model, the array layer in its custom data.
func _impostor_draw(list: Array, layers: Array, material: ShaderMaterial = null,
		quad: QuadMesh = null) -> MultiMeshInstance3D:
	var mm := MultiMesh.new()
	mm.transform_format = MultiMesh.TRANSFORM_3D
	mm.use_custom_data = true
	mm.mesh = quad if quad != null else _impostor_quad
	mm.instance_count = list.size()
	for i in list.size():
		mm.set_instance_transform(i, list[i])
		# An array layer, or a whole custom datum (a patch's layer and slope).
		mm.set_instance_custom_data(i, layers[i] if layers[i] is Color
			else Color(layers[i], 0.0, 0.0, 0.0))
	var draw := MultiMeshInstance3D.new()
	draw.multimesh = mm
	draw.material_override = material if material != null else _impostor_material
	draw.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	return draw


func _finish(build: Dictionary) -> void:
	var key: Vector2i = build["key"]
	var node := Node3D.new()
	node.name = "Chunk_%d_%d" % [key.x, key.y]
	var count := 0
	var transforms: Dictionary = build["transforms"]
	for group: String in transforms:
		var list: Array = transforms[group]
		var name := group.get_slice("#", 0)
		if name == IMPOSTOR_KEY or name == WATER_IMPOSTOR_KEY:
			node.add_child(_impostor_draw(list, build[name],
				_water_impostor_material if name == WATER_IMPOSTOR_KEY else null))
			count += list.size()
			continue
		var mm := MultiMesh.new()
		mm.transform_format = MultiMesh.TRANSFORM_3D
		mm.use_colors = true
		mm.mesh = _mesh(name)
		mm.instance_count = list.size()
		for i in list.size():
			mm.set_instance_transform(i, list[i])
			mm.set_instance_color(i, Color.WHITE)
		var draw := MultiMeshInstance3D.new()
		draw.multimesh = mm
		# A tile's draw of a level that ends hides once every plant in it lies past the end. The
		# visibility range measures to the draw's bounds centre, so the end reaches out by the
		# plant farthest from it: the cut then removes only plants the fade has already taken.
		var end_m := _level_end_m(name)
		if end_m > 0.0:
			var centre := mm.get_aabb().get_center()
			var radius := 0.0
			for at: Transform3D in list:
				radius = maxf(radius, at.origin.distance_to(centre))
			draw.visibility_range_end = end_m + radius
		var sway := _sway_height(name)
		if sway > 0.0:
			draw.set_instance_shader_parameter(&"floor_sway_height_m", sway)
		var form := name.get_slice("_", 0)
		draw.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_ON \
			if not name.ends_with("_lod1") and SHADOW_FORMS.has(form) \
			else GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		node.add_child(draw)
		count += list.size()
	_add_duff(build, node)
	var chunk: Chunk = _chunks.get(key)
	if chunk == null:
		chunk = Chunk.new()
		chunk.key = key
		_chunks[key] = chunk
	if chunk.node != null:
		chunk.node.queue_free()
	chunk.node = node
	chunk.level = build["level"]
	chunk.cover = build["cover"]
	chunk.ground_revision = build["ground_revision"]
	node.visible = _near_shown
	add_child(node)
	if _debug:
		var stand_bytes: PackedByteArray = build["stand"].get("bytes", PackedByteArray())
		var biome_bytes: PackedByteArray = build["biome"].get("bytes", PackedByteArray())
		var cover_bytes: PackedByteArray = build["cover"]
		var open_bytes: PackedByteArray = build["ground"].get("open", PackedByteArray())
		var ids := {}
		for b in biome_bytes:
			ids[b] = int(ids.get(b, 0)) + 1
		print("UNDERSTORY frame %d chunk %s level %d: %d plants; n %d, open %d, cover max %d, stand max %d, biome %s" % [
			Engine.get_process_frames(), key, build["level"], count, build["n"], open_bytes.count(1),
			Array(cover_bytes).max() if cover_bytes.size() > 0 else -1,
			Array(stand_bytes).max() if stand_bytes.size() > 0 else -1, ids])
	chunks_built += 1
	instances_drawn = count
	_mask_dirty = true

func _mesh(name: String) -> ArrayMesh:
	if _meshes.has(name):
		return _meshes[name]
	var mesh: ArrayMesh
	if CARD_FORMS.has(name.get_slice("_", 0)):
		mesh = TreeSpecies._authored_mesh(TreeSpecies.UNDERSTORY_MODEL_DIR, "understory.json",
			name, TreeSpecies.SHRUB_SWAY_PER_M)
	else:
		mesh = TreeSpecies._understory_opaque(name, not SHADOW_FORMS.has(name.get_slice("_", 0)))
	# The floor's own materials, one per form (or opaque kind) and level: no other drawing shares
	# them, and the models sharing one share their switch. A full model ends over its switch band
	# and its reduced model starts there; a reduced rock or log keeps to the ring unthinned.
	var reduced := name.ends_with("_lod1")
	var switch := _switch_m(name)
	var band := Vector2(switch - SWITCH_BAND_M, switch)
	var thins := not SHADOW_FORMS.has(name.get_slice("_", 0))
	for surface in mesh.get_surface_count():
		var material := mesh.surface_get_material(surface) as ShaderMaterial
		if material == null:
			continue
		if not reduced:
			material.set_shader_parameter("floor_fade_m", band)
			continue
		material.set_shader_parameter("floor_fade_in_m", band)
		if not thins:
			continue
		# A reduced model with an impostor ends where the impostor takes over.
		var base := name.trim_suffix("_lod1")
		material.set_shader_parameter("floor_fade_m", Vector2(IMPOSTOR_SWITCH_M - SWITCH_BAND_M,
			IMPOSTOR_SWITCH_M) if _impostor_layers.has(base) else FLOOR_FADE_M)
	_meshes[name] = mesh
	return mesh

# A mesh's height in its model's metres when its form sways (SWAY_FORMS), else 0: the floor's
# opaque material bends it by its share of this (floor_sway_height_m). Once per mesh.
func _sway_height(mesh_name: String) -> float:
	if not _sway_heights.has(mesh_name):
		var base := mesh_name.trim_suffix("_lod1")
		_sway_heights[mesh_name] = _mesh(mesh_name).get_aabb().end.y \
			if SWAY_FORMS.has(base.substr(0, base.rfind("_"))) else 0.0
	return _sway_heights[mesh_name]

func _impostor_sway(model_index: int) -> float:
	if _impostor_sways.size() != _models.size():
		_impostor_sways.resize(_models.size())
		_impostor_sways.fill(-1.0)
	if _impostor_sways[model_index] < 0.0:
		_impostor_sways[model_index] = _sway_height(_models[model_index] + "_lod1")
	return _impostor_sways[model_index]

# The duff under the floor: GROUND_STEP_M cells over the cover lattice, the colour of the set at
# each vertex, dithered out with the cover so its edge frays like the plants'.
func _add_duff(build: Dictionary, node: Node3D) -> void:
	var n: int = build["n"]
	if n < 2:
		return
	var cover: PackedByteArray = build["cover"]
	var heights: PackedFloat32Array = build["ground"]["heights"]
	var origin: Vector2 = build["origin"]
	var surface := SurfaceTool.new()
	surface.begin(Mesh.PRIMITIVE_TRIANGLES)
	var any := false
	for j in n - 1:
		for i in n - 1:
			var k := [j * n + i, (j + 1) * n + i, j * n + i + 1, (j + 1) * n + i + 1]
			if cover[k[0]] == 0 and cover[k[1]] == 0 and cover[k[2]] == 0 and cover[k[3]] == 0:
				continue
			any = true
			for corner in [0, 1, 2, 2, 1, 3]:
				var idx: int = k[corner]
				var xz := origin + Vector2(idx % n, idx / n) * GROUND_STEP_M
				var set_name := _set_at(build, xz)
				var colours: Array = DUFF.get(set_name, DUFF["mesic"])
				var duff := _duff(xz, colours)
				duff.a = cover[idx] / 255.0
				surface.set_normal(Vector3.UP)
				surface.set_color(duff)
				surface.set_uv(Vector2(colours[2].r, colours[2].g))
				surface.set_uv2(Vector2(colours[2].b, maxf(SET_NAMES.find(set_name), 0.0)))
				surface.add_vertex(Vector3(xz.x, heights[idx] + 0.01, xz.y))
	if not any:
		return
	var draw := MeshInstance3D.new()
	draw.mesh = surface.commit()
	draw.material_override = _duff_material()
	draw.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	node.add_child(draw)

func _duff(xz: Vector2, colours: Array) -> Color:
	var noise := 0.5 + 0.5 * sin(xz.x * 7.1 + sin(xz.y * 5.3) * 2.0) * cos(xz.y * 6.7 + sin(xz.x * 4.1) * 2.0)
	noise = clampf((noise - 0.2) / 0.6, 0.0, 1.0)
	var duff: Color = colours[0].lerp(colours[1], noise)
	var grey := (duff.r + duff.g + duff.b) / 3.0
	return Color(lerpf(duff.r, grey, 0.35), lerpf(duff.g, grey, 0.35), lerpf(duff.b, grey, 0.35)) * 0.6

# The duff material: the lit window material, its colour turning with distance to the set's far
# colour (carried in UV and UV2.x) times the floor's baked ground of the set (layer in UV2.y,
# understory_ground.gdshaderinc), the same ground the terrain draws past the rings, so the
# slivers between patches show the floor's structure, not a flat colour.
func _duff_material() -> Material:
	if _materials.has("duff"):
		return _materials["duff"]
	var material := StandardMaterial3D.new()
	material.cull_mode = BaseMaterial3D.CULL_DISABLED
	material.vertex_color_use_as_albedo = true
	material.roughness = 1.0
	material.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA_HASH
	var lit: ShaderMaterial = TreeSpecies.WindowMaterials.create(material)
	var shader := Shader.new()
	shader.code = lit.shader.code.replace("	base *= COLOR;",
		"	vec2 duff_xz = (INV_VIEW_MATRIX * vec4(VERTEX, 1.0)).xz;\n"
		+ "	vec2 duff_uv = duff_xz / UNDERSTORY_TILE_M;\n"
		+ "	vec3 duff_far = vec3(UV, UV2.x) * understory_ground_layer_detail(int(UV2.y + 0.5), duff_xz,"
		+ " dFdx(duff_uv), dFdy(duff_uv));\n"
		+ "	base *= vec4(mix(COLOR.rgb, duff_far, smoothstep(far_band.x, far_band.y, length(VERTEX))),"
		+ " COLOR.a * (1.0 - smoothstep(floor_fade.x, floor_fade.y, length(VERTEX))));").replace(
		"void fragment() {", "#include \"res://scripts/shaders/understory_ground.gdshaderinc\"\n"
		+ "uniform vec2 far_band;\nuniform vec2 floor_fade;\nvoid fragment() {")
	if shader.code == lit.shader.code:
		push_error("Understory floor: the duff shader patch no longer applies")
	lit.shader = shader
	lit.set_shader_parameter("far_band", FAR_BAND_M)
	lit.set_shader_parameter("floor_fade", FLOOR_FADE_M)
	_materials["duff"] = lit
	return lit

# The floor set at a point: the biome texel under it, sampled through a jitter so borders
# interleave. "" where the biome has no floor.
func _set_at(build: Dictionary, xz: Vector2) -> String:
	var biome: Dictionary = build["biome"]
	var jitter := Vector2(sin(xz.x * 0.31 + sin(xz.y * 0.23) * 2.0), cos(xz.y * 0.29 + sin(xz.x * 0.19) * 2.0))
	var p := xz + jitter * BORDER_JITTER_M
	var o: Vector2 = biome["origin"]
	var t: float = biome["texel_m"]
	var w: int = biome["width"]
	var hh: int = biome["height"]
	var i := clampi(floori((p.x - o.x) / t), 0, w - 1)
	var j := clampi(floori((p.y - o.y) / t), 0, hh - 1)
	var id: int = (biome["bytes"] as PackedByteArray)[j * w + i]
	return BIOME_SETS.get(id, "")

# The set whose water forms grow at a point: the lakeshore set where the biome texel under it is
# shore water (_shore_water), else "". Unjittered: the depth, not the biome border, draws the
# water's edge. O(1).
func _water_set_at(build: Dictionary, xz: Vector2) -> String:
	var shore: PackedByteArray = build.get("shore_water", PackedByteArray())
	if shore.is_empty():
		return ""
	var biome: Dictionary = build["biome"]
	var o: Vector2 = biome["origin"]
	var t: float = biome["texel_m"]
	var w: int = biome["width"]
	var i := clampi(floori((xz.x - o.x) / t), 0, w - 1)
	var j := clampi(floori((xz.y - o.y) / t), 0, int(biome["height"]) - 1)
	return BIOME_SETS[LAKESHORE_BIOME] if shore[j * w + i] == 1 else ""

# Per biome texel, 1 where it is water and a lakeshore texel lies within SHORE_REACH_TEXELS of it
# (Chebyshev): the shore's shallows, where its water forms grow. Lakeshore is land within 16 m of
# water (biome derive.rs), so water by a lakeshore has one within two 8 m texels. Empty when the
# grid holds no water or no lakeshore. O(texels * (2 SHORE_REACH_TEXELS + 1)^2) once a chunk.
static func _shore_water(biome: Dictionary) -> PackedByteArray:
	var w: int = biome["width"]
	var hh: int = biome["height"]
	var bytes: PackedByteArray = biome["bytes"]
	var shore := PackedByteArray()
	if not bytes.has(WATER_BIOME) or not bytes.has(LAKESHORE_BIOME):
		return shore
	shore.resize(w * hh)
	var r := SHORE_REACH_TEXELS
	for j in hh:
		for i in w:
			if bytes[j * w + i] != WATER_BIOME:
				continue
			var found := false
			for y in range(maxi(j - r, 0), mini(j + r, hh - 1) + 1):
				for x in range(maxi(i - r, 0), mini(i + r, w - 1) + 1):
					if bytes[y * w + x] == LAKESHORE_BIOME:
						found = true
						break
				if found:
					break
			shore[j * w + i] = int(found)
	return shore

# 0 for a land form, 1 for a water form on the bed, 2 for one at the surface, by the first slice
# of its model name.
static func _water_kind(model_name: String) -> int:
	var form := model_name.get_slice("_", 0)
	if not WATER_FORMS.has(form):
		return 0
	return 2 if SURFACE_FORMS.has(form) else 1

# The height a water form stands at, at xz on the floor ground's lattice (get_floor_ground, `n`
# points of `step` from `origin`): FLOAT_M over the drawn water surface for a floating form (or
# SUNK_M under it for SUNK_SHARE of them, by a hash of xz), the bed for a rooted one, read at the
# nearest lattice point. NAN where that point is land or its depth lies outside WATER_DEPTH_M.
# O(1).
static func _water_height(ground: Dictionary, origin: Vector2, step: float, xz: Vector2, surface: bool) -> float:
	var depths: PackedFloat32Array = ground.get("water_depth", PackedFloat32Array())
	var n: int = ground.get("n", 0)
	if n == 0 or depths.size() != n * n:
		return NAN
	var g: Vector2 = ((xz - origin) / step).round().clamp(Vector2.ZERO, Vector2.ONE * (n - 1))
	var at := int(g.y) * n + int(g.x)
	var depth := depths[at]
	if depth < WATER_DEPTH_M.x or depth > WATER_DEPTH_M.y:
		return NAN
	if surface:
		var sunk := float(_hash(int(xz.x * 100.0) + 7919, int(xz.y * 100.0)) % 10007) / 10007.0 < SUNK_SHARE
		return (ground["water_level"] as PackedFloat32Array)[at] + WATER_SURFACE_LIFT_M \
			+ (-SUNK_M if sunk else FLOAT_M)
	return (ground["heights"] as PackedFloat32Array)[at]

# The share of open-canopy sets over each biome texel and its eight neighbours, about the span of
# the terrain's understory_open_share taps. Switching the ramp off by the set at the point alone
# gave a rocky block in a sparse mesic stand a hard-edged square of duff and grass gap.
static func _open_shares(biome: Dictionary) -> PackedFloat32Array:
	var w: int = biome["width"]
	var hh: int = biome["height"]
	var bytes: PackedByteArray = biome["bytes"]
	var shares := PackedFloat32Array()
	shares.resize(w * hh)
	for j in hh:
		for i in w:
			var open := 0.0
			for dj in range(-1, 2):
				for di in range(-1, 2):
					var id := bytes[clampi(j + dj, 0, hh - 1) * w + clampi(i + di, 0, w - 1)]
					if OPEN_CANOPY_SETS.has(BIOME_SETS.get(id, "")):
						open += 1.0
			shares[j * w + i] = open / 9.0
	return shares

# The open-canopy share at a point, bilinear over the biome texels' shares.
static func _open_share(build: Dictionary, xz: Vector2) -> float:
	var biome: Dictionary = build["biome"]
	var shares: PackedFloat32Array = build["open_share"]
	var o: Vector2 = biome["origin"]
	var t: float = biome["texel_m"]
	var w: int = biome["width"]
	var hh: int = biome["height"]
	var g := ((xz - o) / t - Vector2(0.5, 0.5)).clamp(Vector2.ZERO, Vector2(w - 1.001, hh - 1.001))
	var i := int(g.x)
	var j := int(g.y)
	var f := g - Vector2(i, j)
	var i1 := mini(i + 1, w - 1)
	var j1 := mini(j + 1, hh - 1)
	return lerpf(lerpf(shares[j * w + i], shares[j * w + i1], f.x),
		lerpf(shares[j1 * w + i], shares[j1 * w + i1], f.x), f.y)

# The crown cover ramp at a point, 0 to 1, jittered so the stand edge is no contour.
func _stand_ramp(build: Dictionary, xz: Vector2) -> float:
	var stand: Dictionary = build["stand"]
	if stand.is_empty():
		return 0.0
	var bounds: Vector4 = stand["world_bounds"]
	var w: int = stand["width"]
	var hh: int = stand["height"]
	var g := Vector2((xz.x - bounds.x) / bounds.z * w - 0.5, (xz.y - bounds.y) / bounds.w * hh - 0.5)
	g = g.clamp(Vector2.ZERO, Vector2(w - 1.001, hh - 1.001))
	var i := int(g.x)
	var j := int(g.y)
	var f := g - Vector2(i, j)
	var bytes: PackedByteArray = stand["bytes"]
	var i1 := mini(i + 1, w - 1)
	var j1 := mini(j + 1, hh - 1)
	var a := lerpf(bytes[j * w + i], bytes[j * w + i1], f.x)
	var b := lerpf(bytes[j1 * w + i], bytes[j1 * w + i1], f.x)
	var value := lerpf(a, b, f.y) / 255.0
	var jitter := sin(xz.x * 0.73 + sin(xz.y * 0.41) * 2.0) * cos(xz.y * 0.67 + sin(xz.x * 0.37) * 2.0)
	return smoothstep(STAND_RAMP.x, STAND_RAMP.y, value - 0.025 * jitter)

# The cover lattice, bilinear.
func _cover_at(build: Dictionary, xz: Vector2) -> float:
	var n: int = build["n"]
	var g: Vector2 = ((xz - (build["origin"] as Vector2)) / GROUND_STEP_M).clamp(Vector2.ZERO, Vector2.ONE * (n - 1.001))
	var i := int(g.x)
	var j := int(g.y)
	var f := g - Vector2(i, j)
	var cover: PackedByteArray = build["cover"]
	# The nearest lattice point must be open ground, so plants keep off a road's edge.
	var open: PackedByteArray = build["ground"]["open"]
	if open[int(round(g.y)) * n + int(round(g.x))] == 0:
		return 0.0
	return lerpf(lerpf(cover[j * n + i], cover[j * n + i + 1], f.x),
		lerpf(cover[(j + 1) * n + i], cover[(j + 1) * n + i + 1], f.x), f.y) / 255.0

# The rotation that turns up onto the ground's normal at xz, read over TILT_REACH_M either side.
func _ground_tilt(build: Dictionary, xz: Vector2) -> Basis:
	var dx := _height_at(build, xz + Vector2(TILT_REACH_M, 0.0)) - _height_at(build, xz - Vector2(TILT_REACH_M, 0.0))
	var dz := _height_at(build, xz + Vector2(0.0, TILT_REACH_M)) - _height_at(build, xz - Vector2(0.0, TILT_REACH_M))
	var normal := Vector3(-dx, 2.0 * TILT_REACH_M, -dz).normalized()
	return Basis(Quaternion(Vector3.UP, normal))

func _height_at(build: Dictionary, xz: Vector2) -> float:
	var n: int = build["n"]
	var step: float = build.get("step", GROUND_STEP_M)
	var g: Vector2 = ((xz - (build["origin"] as Vector2)) / step).clamp(Vector2.ZERO, Vector2.ONE * (n - 1.001))
	var i := int(g.x)
	var j := int(g.y)
	var f := g - Vector2(i, j)
	var heights: PackedFloat32Array = build["ground"]["heights"]
	return lerpf(lerpf(heights[j * n + i], heights[j * n + i + 1], f.x),
		lerpf(heights[(j + 1) * n + i], heights[(j + 1) * n + i + 1], f.x), f.y)

# The far chunks out to PATCH_END_M: wanted, dropped and built after the near ones, with what
# is left of the frame's budget.
# The far chunks the camera wants, each with its nearest distance; drops the others.
func _far_wanted(eye: Vector2, height: float) -> Dictionary:
	var wanted := {}
	var shown := height < PATCH_END_M.y
	if shown != _far_shown:
		_far_shown = shown
		for entry: Dictionary in _far.values():
			var far_node: Node3D = entry["node"]
			if far_node != null:
				far_node.visible = shown
	if not shown:
		return wanted
	if not _patch_sets.is_empty():
		var reach := ceili(PATCH_END_M.y / FAR_CHUNK_M)
		var at := Vector2i(floori(eye.x / FAR_CHUNK_M), floori(eye.y / FAR_CHUNK_M))
		for dz in range(-reach, reach + 1):
			for dx in range(-reach, reach + 1):
				var key := at + Vector2i(dx, dz)
				var d := _chunk_distance(key, eye, height, FAR_CHUNK_M)
				if d < PATCH_END_M.y:
					wanted[key] = d
	for key: Vector2i in _far.keys():
		if not wanted.has(key):
			var node: Node = _far[key]["node"]
			if node != null:
				node.queue_free()
			_far.erase(key)
	if not _far_building.is_empty() and not wanted.has(_far_building["key"]):
		_far_building = {}
	return wanted

# The nearest wanted far chunk not built for the current biome map, or an unwanted key.
func _next_far(wanted: Dictionary) -> Vector2i:
	var best := Vector2i(1 << 30, 0)
	var best_d := INF
	for key: Vector2i in wanted:
		if int(_far.get(key, {}).get("revision", -1)) == _biome_revision:
			continue
		if wanted[key] < best_d:
			best_d = wanted[key]
			best = key
	return best

# A far chunk reads its ground at FAR_STEP_M, its biome grid and stand; its patch cells then lay
# out in rows.
func _begin_far(key: Vector2i) -> Dictionary:
	var origin := Vector2(key) * FAR_CHUNK_M
	var ground: Dictionary = _sim.get_floor_ground(origin, FAR_CHUNK_M, FAR_STEP_M)
	var pad := BORDER_JITTER_M + 8.0
	var biome: Dictionary = _sim.get_biome_grid(Rect2(origin - Vector2.ONE * pad,
		Vector2.ONE * (FAR_CHUNK_M + 2.0 * pad)))
	var build := {"key": key, "origin": origin, "ground": ground, "biome": biome,
		"stand": _sim.get_vegetation_stand_cover(origin, FAR_CHUNK_M), "n": int(ground.get("n", 0)),
		"step": FAR_STEP_M, "row": 0, "transforms": [], "layers": [], "revision": _biome_revision,
		"ground_revision": _ground_revision(origin, FAR_CHUNK_M)}
	var n: int = build["n"]
	var cover := PackedByteArray()
	cover.resize(n * n)
	build["cover"] = cover
	if n == 0 or biome.is_empty():
		build["row"] = 1 << 20
	else:
		build["open_share"] = _open_shares(biome)
	return build

# The cover lattice's rows first (FAR_STEP_M, as a near chunk's cover at GROUND_STEP_M), then the
# patch cells' rows.
func _step_far(build: Dictionary, started: int) -> bool:
	var n: int = build["n"]
	var cells := int(FAR_CHUNK_M / PATCH_STEP_M)
	while build["row"] < n + cells:
		if Time.get_ticks_usec() - started >= _frame_budget_us:
			return false
		var j: int = build["row"]
		build["row"] = j + 1
		if j < n:
			_far_cover_row(build, j)
			continue
		for i in cells:
			_place_patch(build, Vector2i(i, j - n))
	return true

func _far_cover_row(build: Dictionary, j: int) -> void:
	var n: int = build["n"]
	var origin: Vector2 = build["origin"]
	var open: PackedByteArray = build["ground"]["open"]
	var cover: PackedByteArray = build["cover"]
	for i in n:
		var xz := origin + Vector2(i, j) * FAR_STEP_M
		if open[j * n + i] == 1 and _set_at(build, xz) != "":
			cover[j * n + i] = int(lerpf(_stand_ramp(build, xz), 1.0, _open_share(build, xz)) * 255.0)

# One PATCH_STEP_M cell: a patch of the set at a point moved from the cell's centre, wherever the
# cover lattice within its reach has any; its variant, offset, turn and edge seed from the
# cell's hash. The shader frays it by the lattice and rounds its edge.
func _place_patch(build: Dictionary, cell: Vector2i) -> void:
	var origin: Vector2 = build["origin"]
	var key := Vector2i(floori(origin.x / PATCH_STEP_M), floori(origin.y / PATCH_STEP_M)) + cell
	var h := _hash(key.x, key.y)
	var h2 := _hash(key.y + 7919, key.x - 104729)
	var shift := Vector2(float(h2 % 1000) / 1000.0, float((h2 >> 10) % 1000) / 1000.0) - Vector2(0.5, 0.5)
	var xz: Vector2 = origin + (Vector2(cell) + Vector2(0.5, 0.5) + shift * 2.0 * PATCH_JITTER) * PATCH_STEP_M
	var layers: Array = _patch_sets.get(_set_at(build, xz), [])
	if layers.is_empty():
		return
	var n: int = build["n"]
	var cover: PackedByteArray = build["cover"]
	var reach := PATCH_M * 0.5
	var lo := ((xz - origin - Vector2.ONE * reach) / FAR_STEP_M).floor()
	var hi := ((xz - origin + Vector2.ONE * reach) / FAR_STEP_M).ceil()
	var any := false
	for j in range(clampi(int(lo.y), 0, n - 1), clampi(int(hi.y), 0, n - 1) + 1):
		for i in range(clampi(int(lo.x), 0, n - 1), clampi(int(hi.x), 0, n - 1) + 1):
			any = any or cover[j * n + i] > 0
	if not any:
		return
	# The ground's slope across the patch (height per metre along world x and z).
	var slope := Vector2(_height_at(build, xz + Vector2(reach, 0.0)) - _height_at(build, xz - Vector2(reach, 0.0)),
		_height_at(build, xz + Vector2(0.0, reach)) - _height_at(build, xz - Vector2(0.0, reach))) / PATCH_M
	# A patch lies on its ground, PATCH_M a side along the slope, but the cells step PATCH_STEP_M
	# across the map: down a slope of grade g a cell holds sqrt(1 + g^2) times as much ground, and
	# past a 0.75 grade one patch no longer covers it, so the steep ground between showed as dark
	# gaps in a band on a rock face. Such a cell lays its patches along the fall line, as many as
	# keep each one's share of the slope within PATCH_SLOPE_SHARE_M.
	var count := mini(ceili(sqrt(1.0 + slope.length_squared()) * PATCH_STEP_M / PATCH_SLOPE_SHARE_M),
		PATCH_SLOPE_MOST)
	var fall := slope.normalized() * PATCH_STEP_M
	for k in count:
		var at := xz + fall * ((k + 0.5) / count - 0.5)
		var hk := h if k == 0 else _hash(h, k)
		var turn := float((hk >> 4) % 3600) / 3600.0 * TAU
		(build["transforms"] as Array).append(Transform3D(Basis(Vector3.UP, turn),
			Vector3(at.x, _height_at(build, at), at.y)))
		# The slope turned into the patch's own frame (its basis turns world x, z by `turn`), for
		# the shader's ground plane; `a` seeds its ragged edge.
		(build["layers"] as Array).append(Color(layers[hk % layers.size()],
			cos(turn) * slope.x - sin(turn) * slope.y, sin(turn) * slope.x + cos(turn) * slope.y,
			float(((h2 >> 20) + 337 * k) % 1000) / 1000.0))

func _finish_far(build: Dictionary) -> void:
	var key: Vector2i = build["key"]
	var old: Node = _far.get(key, {}).get("node")
	if old != null:
		old.queue_free()
	var node: MultiMeshInstance3D = null
	var list: Array = build["transforms"]
	if not list.is_empty():
		# The chunk's own material: the patch material with its cover lattice.
		var material := _patch_material.duplicate() as ShaderMaterial
		var n: int = build["n"]
		material.set_shader_parameter("patch_cover", ImageTexture.create_from_image(
			Image.create_from_data(n, n, false, Image.FORMAT_R8, build["cover"])))
		var origin: Vector2 = build["origin"]
		material.set_shader_parameter("patch_cover_bounds", Vector4(origin.x - 0.5 * FAR_STEP_M,
			origin.y - 0.5 * FAR_STEP_M, n * FAR_STEP_M, n * FAR_STEP_M))
		node = _impostor_draw(list, build["layers"], material, _patch_quad)
		node.visible = _far_shown
		node.name = "Far_%d_%d" % [key.x, key.y]
		add_child(node)
	_far[key] = {"node": node, "revision": build["revision"], "ground": build["ground_revision"]}
	if _debug:
		print("UNDERSTORY frame %d far %s" % [Engine.get_process_frames(), key])

static func _random(xz: Vector2) -> float:
	return float(_hash(int(xz.x * 100.0), int(xz.y * 100.0)) % 10007) / 10007.0

static func _hash(x: int, z: int) -> int:
	var h := (x * 73856093) ^ (z * 19349663)
	h = (h ^ (h >> 13)) * 1274126177
	return absi(h ^ (h >> 16))

# The cover of the built chunks as one R8 texture around the camera, for the grass to thin under.
func _update_mask(eye: Vector2) -> void:
	var reach := ceili(REDUCED_M / CHUNK_M) + 1
	var origin := (Vector2(floori(eye.x / CHUNK_M), floori(eye.y / CHUNK_M)) - Vector2.ONE * reach) * CHUNK_M
	if origin != _mask_origin:
		_mask_origin = origin
		_mask_dirty = true
	if not _mask_dirty:
		return
	_mask_dirty = false
	var size := int((2 * reach + 1) * CHUNK_M / MASK_TEXEL_M)
	var image := Image.create(size, size, false, Image.FORMAT_R8)
	var per := int(CHUNK_M / MASK_TEXEL_M)
	# Hidden chunks thin no grass.
	for key: Vector2i in (_chunks if _near_shown else {}):
		var chunk: Chunk = _chunks[key]
		var n := int(sqrt(chunk.cover.size()))
		if n < per:
			continue
		var base := Vector2i(((Vector2(key) * CHUNK_M - origin) / MASK_TEXEL_M).round())
		var piece := Image.create_from_data(n, n, false, Image.FORMAT_R8, chunk.cover)
		image.blit_rect(piece, Rect2i(0, 0, per, per), base)
	if _mask_texture == null or _mask_texture.get_size() != Vector2(size, size):
		_mask_texture = ImageTexture.create_from_image(image)
	else:
		_mask_texture.update(image)
	var bounds := Vector4(origin.x, origin.y, size * MASK_TEXEL_M, size * MASK_TEXEL_M)
	var grass: Node = get_parent().get_node_or_null("Grass")
	if grass == null:
		return
	for draw in grass.find_children("*", "MultiMeshInstance3D", true, false):
		var material := (draw as MultiMeshInstance3D).material_override as ShaderMaterial
		if material != null:
			material.set_shader_parameter("understory_mask", _mask_texture)
			material.set_shader_parameter("understory_world_bounds", bounds)
			material.set_shader_parameter("understory_fade_m", FLOOR_FADE_M)
