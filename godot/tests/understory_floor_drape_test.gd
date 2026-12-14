# SPDX-License-Identifier: GPL-3.0-or-later

## The forest floor's drape (understory_floor.gd `_drape`): the ground under the floor is the
## terrain's drawn triangles, a PlaneMesh's on its (1, 0)-(0, 1) diagonal and graded cells' on
## (0, 0)-(1, 1), at the patch's step, not the bilinear source the graded query answers.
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
	if _failures > 0:
		push_error("understory_floor_drape_test: %d failures" % _failures)
		quit(1)
		return
	print("understory_floor_drape_test: ok")
	quit(0)

func _near(value: float, expected: float, message: String) -> void:
	_expect(absf(value - expected) < 1e-4, "%s: %f, expected %f" % [message, value, expected])

func _expect(condition: bool, message: String) -> void:
	if not condition:
		_failures += 1
		push_error(message)
