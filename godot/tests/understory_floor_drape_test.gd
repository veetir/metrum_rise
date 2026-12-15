# SPDX-License-Identifier: GPL-3.0-or-later

## The forest floor's drape (understory_floor.gd `_drape`): the ground under the floor is the
## terrain's drawn triangles, a PlaneMesh's on its (1, 0)-(0, 1) diagonal and graded cells' on
## (0, 0)-(1, 1), at the patch's step, not the bilinear source the graded query answers.
## And its water forms (VEG-47): a lily floats at the water's surface, a reed roots on the bed,
## both only in shallow water and only by a shore.
## And its outcrops (VEG-48): bedrock slabs on a steep slope, none on flat ground, the same rocks
## whichever chunk lays them.
extends SceneTree

const Floor := preload("res://scripts/renderers/understory_floor.gd")

var _failures := 0

func _initialize() -> void:
	# A 3 x 3 sample grid starting at grid index (2, 2); one twisted cell at its low corner:
	# h00 0, h10 0, h01 0, h11 4, so the twist is 4.
	var base := PackedFloat32Array([0, 0, 0, 0, 4, 0, 0, 0, 0])
	var first := Vector2i(2, 2)
	var size := Vector2i(3, 3)
	var at := func(fx: float, fz: float) -> Vector2: return Vector2(2.0 + fx, 2.0 + fz)
	# Bilinear: fx fz twist.
	_near(Floor._bilinear(base, first, size, at.call(0.5, 0.5), 1), 1.0, "bilinear at the centre")
	# PlaneMesh: the near triangle is flat (h00, h10, h01 all 0), the far one rises to h11.
	_near(Floor._triangle(base, first, size, at.call(0.25, 0.25), 1, false), 0.0, "PlaneMesh near triangle")
	_near(Floor._triangle(base, first, size, at.call(0.75, 0.75), 1, false), 2.0, "PlaneMesh far triangle")
	_near(Floor._triangle(base, first, size, at.call(0.5, 0.5), 1, false), 0.0, "PlaneMesh on its diagonal")
	# Graded cells: along the (0, 0)-(1, 1) diagonal the height climbs to h11 linearly.
	_near(Floor._triangle(base, first, size, at.call(0.5, 0.5), 1, true), 2.0, "cells on their diagonal")
	_near(Floor._triangle(base, first, size, at.call(0.75, 0.25), 1, true), 1.0, "cells, x side")
	_near(Floor._triangle(base, first, size, at.call(0.25, 0.75), 1, true), 1.0, "cells, z side")
	# Every surface passes through the samples.
	for corner: Vector2 in [Vector2(0, 0), Vector2(0.999, 0.999)]:
		var g: Vector2 = at.call(corner.x, corner.y)
		var expected := 0.0 if corner == Vector2.ZERO else 4.0 * 0.999 * 0.999
		_near(Floor._bilinear(base, first, size, g, 1), expected, "bilinear at %s" % corner)
	# A step of 2 spans the grid's whole 2 x 2 cells with corners at indices 2 and 4: all zero.
	_near(Floor._triangle(base, first, size, Vector2(3.0, 3.0), 2, false), 0.0, "step 2 corners")
	# A cell leaving the samples answers NAN, and the drape leaves that point alone.
	_expect(is_nan(Floor._triangle(base, first, size, Vector2(4.5, 2.5), 1, false)), "outside the samples")
	_expect(is_nan(Floor._bilinear(base, first, size, Vector2(1.5, 2.5), 1)), "before the samples")
	_water_forms()
	_outcrops()
	if _failures > 0:
		push_error("understory_floor_drape_test: %d failures" % _failures)
		quit(1)
		return
	print("understory_floor_drape_test: ok")
	quit(0)

func _water_forms() -> void:
	_expect(Floor._water_kind("lily_white_a") == 2, "a lily floats")
	_expect(Floor._water_kind("reed_common") == 1, "a reed roots")
	_expect(Floor._water_kind("lichen_cup") == 0 and Floor._water_kind("rock_lily") == 0, "land forms")
	# A 3 x 3 lattice at 1 m from (10, 20): land on the first row, 0.5 m of water on the second,
	# 2 m on the third. Ground at 5, the bed 4.5 and 3; the water stands at 5.
	var ground := {"n": 3,
		"heights": PackedFloat32Array([5, 5, 5, 4.5, 4.5, 4.5, 3, 3, 3]),
		"water_depth": PackedFloat32Array([0, 0, 0, 0.5, 0.5, 0.5, 2, 2, 2]),
		"water_level": PackedFloat32Array([0, 0, 0, 5, 5, 5, 5, 5, 5])}
	var origin := Vector2(10, 20)
	_near(Floor._water_height(ground, origin, 1.0, Vector2(11.2, 21.1), true), 5.0, "a lily at the surface")
	_near(Floor._water_height(ground, origin, 1.0, Vector2(11.2, 21.1), false), 4.5, "a reed on the bed")
	_expect(is_nan(Floor._water_height(ground, origin, 1.0, Vector2(11, 20.2), true)), "none on land")
	_expect(is_nan(Floor._water_height(ground, origin, 1.0, Vector2(11, 22), true)), "none in deep water")
	_expect(is_nan(Floor._water_height({"n": 3}, origin, 1.0, Vector2(11, 21), true)), "none without depths")
	# Water two texels from a lakeshore is the shore's; three away, or by meadow, is not.
	var biome := {"width": 5, "height": 1, "bytes": PackedByteArray([7, 11, 11, 11, 6])}
	_expect(Floor._shore_water(biome) == PackedByteArray([0, 1, 1, 0, 0]), "shore water by a lakeshore")
	biome["bytes"] = PackedByteArray([6, 11, 11, 11, 6])
	_expect(Floor._shore_water(biome).is_empty(), "no shore water by meadow")

func _outcrops() -> void:
	var steep := _plane(Vector2.ZERO, 1.5)
	var slabs := 0
	for tile: Vector2 in [Vector2(0, 0), Vector2(12, 0), Vector2(0, 12), Vector2(12, 12)]:
		for site: Dictionary in Floor._outcrops(steep, Vector2.ZERO, 1.0, tile):
			slabs += int(site["slab"])
			_expect(site["slab"], "a slope this steep grows slabs, not boulders")
	_expect(slabs > 0, "slabs on a steep slope")
	_expect(Floor._outcrops(_plane(Vector2.ZERO, 0.0), Vector2.ZERO, 1.0, Vector2(12, 12)).is_empty(),
		"no outcrops on flat ground")
	# The tile at (0, 0) seen from a chunk at (-12, 0) holds the same rocks.
	var here := Floor._outcrops(steep, Vector2.ZERO, 1.0, Vector2(0, 0))
	var there := Floor._outcrops(_plane(Vector2(-12, 0), 1.5), Vector2(-12, 0), 1.0, Vector2(0, 0))
	_expect(here.size() == there.size(), "the same sites from either chunk")
	for k in mini(here.size(), there.size()):
		_expect(here[k]["xz"] == there[k]["xz"] and here[k]["pick"] == there[k]["pick"],
			"site %d from either chunk" % k)

# A 25 x 25 lattice at 1 m from `origin`, all open, rising `grade` metres a metre along x.
func _plane(origin: Vector2, grade: float) -> Dictionary:
	var heights := PackedFloat32Array()
	var open := PackedByteArray()
	for j in 25:
		for i in 25:
			heights.append((origin.x + i) * grade)
			open.append(1)
	return {"n": 25, "heights": heights, "open": open}

func _near(value: float, expected: float, message: String) -> void:
	_expect(absf(value - expected) < 1e-4, "%s: %f, expected %f" % [message, value, expected])

func _expect(condition: bool, message: String) -> void:
	if not condition:
		_failures += 1
		push_error(message)
