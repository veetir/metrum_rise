# SPDX-License-Identifier: GPL-3.0-or-later

## Tyre marks behind the driven car (docs/vehicles.md "Drive mode"). A ring of MAX_MARKS flat
## quads: a new one replaces the oldest, and each fades HOLD_S after it was laid. Laying one is
## O(1) and all of them are one draw. Nothing saves them.
extends MultiMeshInstance3D

const MARKS_SHADER := preload("res://scripts/shaders/tyre_marks.gdshader")
const MAX_MARKS := 4096
const HOLD_S := 60.0
const FADE_S := 30.0
# A quad's length; shorter steps wait for the next frame.
const STEP_M := 0.25
const LIFT_M := 0.015

var _next := 0
var _now := 0.0
var _last_laid := -INF
# Each wheel's last point, or null when its tyre does not slide.
var _from: Array[Variant] = [null, null]


func _init() -> void:
	name = "TyreMarks"
	var quad := PlaneMesh.new()
	quad.size = Vector2.ONE
	var paint := ShaderMaterial.new()
	paint.shader = MARKS_SHADER
	paint.set_shader_parameter("hold_s", HOLD_S)
	paint.set_shader_parameter("fade_s", FADE_S)
	quad.material = paint
	multimesh = MultiMesh.new()
	multimesh.transform_format = MultiMesh.TRANSFORM_3D
	multimesh.use_custom_data = true
	multimesh.mesh = quad
	multimesh.instance_count = MAX_MARKS
	multimesh.visible_instance_count = 0
	# Around wherever the car goes, so the engine never measures the ring again.
	custom_aabb = AABB(Vector3(-1e5, -1e4, -1e5), Vector3(2e5, 2e4, 2e5))
	cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	set_process(false)


func _process(delta: float) -> void:
	_now += delta
	(multimesh.mesh as PlaneMesh).material.set_shader_parameter("now", _now)
	if _now - _last_laid > HOLD_S + FADE_S:
		clear()


## Continues wheel `wheel`'s mark to `at`, `width` wide and `strength` dark (0 lifts the tyre).
func lay(wheel: int, at: Vector3, width: float, strength: float) -> void:
	if strength <= 0.0:
		_from[wheel] = null
		return
	at.y += LIFT_M
	if _from[wheel] == null:
		_from[wheel] = at
		return
	var from: Vector3 = _from[wheel]
	var along := at - from
	if along.length() < STEP_M:
		return
	_from[wheel] = at
	var across := along.cross(Vector3.UP).normalized() * width
	var frame := Basis(across, Vector3.UP, along)
	multimesh.set_instance_transform(_next, Transform3D(frame, (from + at) * 0.5))
	multimesh.set_instance_custom_data(_next, Color(_now, strength, 0.0, 0.0))
	_next = (_next + 1) % MAX_MARKS
	multimesh.visible_instance_count = maxi(multimesh.visible_instance_count, _next if _next > 0 else MAX_MARKS)
	_last_laid = _now
	set_process(true)


func lift() -> void:
	_from = [null, null]


func clear() -> void:
	lift()
	_next = 0
	_now = 0.0
	_last_laid = -INF
	multimesh.visible_instance_count = 0
	set_process(false)
