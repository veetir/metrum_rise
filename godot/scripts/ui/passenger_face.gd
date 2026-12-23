# SPDX-License-Identifier: GPL-3.0-or-later

## The passenger's face while they ride (docs/vehicles.md "Jobs"), at the bottom left: it looks round,
## winces at a knock, and gets angrier with every knock and every second off the road.
extends Control

const UIStyle := preload("res://scripts/ui/ui_style.gd")

const EDGE := 26.0
const BOX := Vector2(132.0, 142.0)
const CORNER := 24
const HEAD := Vector2(36.0, 43.0)
const MIDDLE := Vector2(66.0, 70.0)
const INK := Color(0.09, 0.07, 0.07)
const FLUSH := Color(0.86, 0.16, 0.10)
# A knock this hard is felt; one FULL_MPS harder than that costs all their patience.
const FELT_MPS := 2.0
const FULL_MPS := 26.0
const LEAST_ANGER := 0.12
const WINCE_S := 0.45
# Anger a second off the road, and what a second on it calms.
const OFF_ROAD_RATE := 0.11
const CALM_RATE := 0.035
# How long they look one way.
const LOOK_S := Vector2(0.5, 1.9)
# The walkers' colours by look (agent_vat.gdshader), and the palettes' skin as the sun shows it.
const TOPS: Array[Color] = [
	Color(0.16, 0.22, 0.36), Color(0.86, 0.86, 0.84), Color(0.12, 0.12, 0.13), Color(0.58, 0.16, 0.16),
	Color(0.20, 0.36, 0.24), Color(0.75, 0.60, 0.22), Color(0.44, 0.60, 0.75), Color(0.48, 0.48, 0.48),
	Color(0.40, 0.12, 0.18), Color(0.75, 0.67, 0.55), Color(0.16, 0.44, 0.44), Color(0.80, 0.44, 0.20),
	Color(0.55, 0.42, 0.62), Color(0.30, 0.30, 0.34)]
const HAIRS: Array[Color] = [
	Color(0.08, 0.07, 0.06), Color(0.22, 0.14, 0.09), Color(0.37, 0.25, 0.16), Color(0.72, 0.59, 0.37),
	Color(0.59, 0.57, 0.55), Color(0.43, 0.20, 0.12)]
const HAIR_SALT := 84.0
const SKIN_MAN := Color(0.80, 0.56, 0.37)
const SKIN_WOMAN := Color(0.85, 0.65, 0.45)

## 0 content to 1 furious.
var anger := 0.0

var _top := TOPS[0]
var _hair := HAIRS[0]
var _skin := SKIN_MAN
var _woman := false
var _wince_s := 0.0
var _wince := 1.0
var _look := 0.0
var _look_to := 0.0
var _look_s := 0.0
var _blink_s := 2.0
var _smile_s := 0.0
var _off_road := false
var _unit := 1.0


func _init() -> void:
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	clip_contents = true
	visible = false
	set_process(false)


## Someone got in: `look` and `woman` as they are drawn on the street.
func board(look: float, woman: bool) -> void:
	_top = TOPS[_pick(look, 1.0, TOPS.size())]
	_hair = HAIRS[_pick(look, HAIR_SALT, HAIRS.size())]
	_woman = woman
	_skin = SKIN_WOMAN if woman else SKIN_MAN
	anger = 0.0
	_wince_s = 0.0
	_smile_s = 2.5
	_off_road = false
	visible = true
	set_process(true)


func leave() -> void:
	visible = false
	set_process(false)


## The car ran into something at `mps`.
func knock(mps: float) -> void:
	if mps < FELT_MPS or not is_processing():
		return
	# A long scrape along a wall is one knock.
	if _wince_s <= 0.0:
		anger = minf(anger + maxf((mps - FELT_MPS) / FULL_MPS, LEAST_ANGER), 1.0)
	_wince_s = WINCE_S
	_wince = clampf(mps / 14.0, 0.45, 1.0)
	_smile_s = 0.0


func drive_on(off_road: bool) -> void:
	_off_road = off_road


## A shader's pick() (agent_vat.gdshader).
static func _pick(look: float, salt: float, count: int) -> int:
	return mini(int(fposmod(look * salt, 1.0) * count), count - 1)


func _process(delta: float) -> void:
	_unit = UIStyle.ui_scale()
	size = BOX * _unit
	position = Vector2(EDGE * _unit, get_parent_area_size().y - (EDGE + BOX.y) * _unit)
	anger = clampf(anger + (OFF_ROAD_RATE if _off_road else -CALM_RATE) * delta, 0.0, 1.0)
	_wince_s = maxf(_wince_s - delta, 0.0)
	_smile_s = maxf(_smile_s - delta, 0.0)
	_blink_s -= delta
	if _blink_s < -0.12:
		_blink_s = randf_range(1.5, 4.5)
	_look_s -= delta
	if _look_s <= 0.0:
		# To the other side or back to the road; an angry one mostly glares at the driver.
		_look_s = randf_range(LOOK_S.x, LOOK_S.y)
		_look_to = 0.0 if randf() < 0.35 + anger * 0.4 else (-1.0 if randf() < 0.5 else 1.0)
	_look = lerpf(_look, _look_to, 1.0 - exp(-14.0 * delta))
	queue_redraw()


func _draw() -> void:
	var shell := StyleBoxFlat.new()
	shell.bg_color = Color(UIStyle.BG_HUD_SHELL.lerp(FLUSH, anger * 0.35), UIStyle.BG_HUD_SHELL.a)
	shell.set_corner_radius_all(int(CORNER * _unit))
	draw_style_box(shell, Rect2(Vector2.ZERO, size))
	var hurt := _wince * _wince_s / WINCE_S
	var shake := hurt * 7.0 + smoothstep(0.75, 1.0, anger) * 1.2
	var time := Time.get_ticks_msec() * 0.001
	var at := MIDDLE + Vector2(sin(time * 71.0), sin(time * 53.0) + hurt * 0.8) * shake
	var skin := _skin.lerp(FLUSH, anger * 0.5)
	var shade := skin.darkened(0.22)
	# Shoulders, behind the head: they stay while it turns.
	_round(Vector2(MIDDLE.x, BOX.y + 12.0), Vector2(54.0, 34.0), _top)
	if _woman:
		_round(at + Vector2(-_look * 2.0, 8.0), HEAD * Vector2(1.24, 1.12), _hair)
	_round(at + Vector2(0.0, 40.0), Vector2(14.0, 20.0), shade)
	for side: float in [-1.0, 1.0]:
		if not _woman:
			_round(at + Vector2(side * HEAD.x - _look * 4.0, 4.0), Vector2(7.0, 10.0), shade)
	_round(at + Vector2(-_look * 1.5, -7.0), HEAD * 1.09, _hair)
	_round(at + Vector2(0.0, 2.0), HEAD, skin)
	_fringe(at)
	# The features slide over the head as it turns.
	var face := at + Vector2(_look * 9.0, 4.0)
	_eyes(face, hurt)
	_round(face + Vector2(_look * 4.0, 9.0), Vector2(5.0, 6.5), shade)
	_mouth(face + Vector2(_look * 1.5, 25.0), hurt)


# The hair over the forehead, along the head's own outline.
func _fringe(at: Vector2) -> void:
	var points := PackedVector2Array()
	for i in 25:
		var angle := lerpf(PI + 0.46, TAU - 0.46, i / 24.0)
		points.append(at + Vector2(cos(angle), sin(angle)) * HEAD * 1.05)
	# Highest at the parting, down to the arc's ends on both sides.
	var part := (0.45 if _woman else 0.15) + _look * 0.2
	var rise := 13.0 if _woman else 6.0
	for i in range(1, 16):
		var across := lerpf(1.0, -1.0, i / 16.0)
		var up := (across + 1.0) / (part + 1.0) if across < part else (1.0 - across) / (1.0 - part)
		points.append(at + Vector2(across * HEAD.x * 0.94, -20.0 - rise * pow(up, 0.6)))
	_shape(points, _hair)


func _eyes(face: Vector2, hurt: float) -> void:
	var blink := _blink_s < 0.0
	for side: float in [-1.0, 1.0]:
		# The far eye is narrower on a turned head.
		var narrow := 1.0 - 0.22 * maxf(side * _look, 0.0)
		var eye := face + Vector2(side * 14.5 * narrow, -4.0)
		if hurt > 0.25:
			_stroke([eye + Vector2(side * 7.0, -6.0), eye + Vector2(-side * 5.0, 0.0), eye + Vector2(side * 7.0, 6.0)], 3.4)
		elif blink:
			_stroke([eye + Vector2(-7.0, 0.0), eye + Vector2(7.0, 0.0)], 3.0)
		else:
			var open := 8.5 - anger * 2.8
			_round(eye, Vector2(8.6 * narrow, open), Color.WHITE)
			_round(eye + Vector2(_look * 3.6, 0.5), Vector2(4.0, minf(4.6, open)), INK)
		# Brows: down to the nose with anger, up when content.
		var inner := lerpf(-15.0, -8.0, anger) + hurt * 4.0
		var outer := lerpf(-13.0, -18.5, anger)
		_stroke([eye + Vector2(side * 10.0, outer), eye + Vector2(-side * 8.0, inner)], 4.0 + anger * 1.8, _hair.darkened(0.25))


func _mouth(at: Vector2, hurt: float) -> void:
	if hurt > 0.25:
		_round(at + Vector2(0.0, 1.0), Vector2(9.0, 6.0 + hurt * 5.0), INK)
		return
	if anger > 0.7:
		# Teeth.
		var half := Vector2(14.0, 6.0)
		_box(at, half + Vector2.ONE * 2.0, INK)
		_box(at, half, Color(0.95, 0.94, 0.9))
		_stroke([at - Vector2(half.x, 0.0), at + Vector2(half.x, 0.0)], 1.8)
		for x: float in [-7.0, 0.0, 7.0]:
			_stroke([at + Vector2(x, -half.y), at + Vector2(x, half.y)], 1.8)
		return
	var bend := lerpf(3.0, -7.0, smoothstep(0.05, 0.6, anger)) + (4.0 if _smile_s > 0.0 else 0.0)
	var points: Array[Vector2] = []
	for i in 9:
		var across := i / 4.0 - 1.0
		points.append(at + Vector2(across * 12.0, bend * (0.5 - across * across)))
	_stroke(points, 3.4)


func _round(at: Vector2, radius: Vector2, colour: Color) -> void:
	draw_set_transform(at * _unit, 0.0, Vector2(radius.x / radius.y, 1.0))
	draw_circle(Vector2.ZERO, radius.y * _unit, colour, true, -1.0, true)
	draw_set_transform(Vector2.ZERO)


func _box(at: Vector2, half: Vector2, colour: Color) -> void:
	draw_rect(Rect2((at - half) * _unit, half * 2.0 * _unit), colour)


func _shape(points: PackedVector2Array, colour: Color) -> void:
	for i in points.size():
		points[i] *= _unit
	draw_colored_polygon(points, colour)
	points.append(points[0])
	draw_polyline(points, colour, 1.5 * _unit, true)


func _stroke(points: Array[Vector2], thick: float, colour := INK) -> void:
	var line := PackedVector2Array()
	for point in points:
		line.append(point * _unit)
	draw_polyline(line, colour, thick * _unit, true)
	for end: Vector2 in [line[0], line[-1]]:
		draw_circle(end, thick * 0.5 * _unit, colour, true, -1.0, true)
