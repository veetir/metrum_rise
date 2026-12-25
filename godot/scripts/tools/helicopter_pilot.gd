# SPDX-License-Identifier: GPL-3.0-or-later

## Flies a HelicopterBody from where it is to a landing spot (docs/vehicles.md "Flights of their
## own"): up, over in a straight line, down in a slope and the last metres straight down.
extends RefCounted

const HelicopterBody := preload("res://scripts/tools/helicopter_body.gd")

# So high over what is below, and over the higher of the two ends.
const CRUISE_M := 55.0
# It leaves and arrives steeper than people fly: over the roofs and trees beside the spot.
const SLOPE := 0.6
const OVER_SPOT_M := 9.0
# Closer than this it no longer turns its nose but slides over the spot.
const SLIDE_M := 25.0
const DOWN_FROM_M := 2.0
const BRAKING := 4.0
# It flies more calmly than a player may, so fast and with this share of the turn and the climb.
const CRUISE_MPS := 36.0
const CALM := 0.78

var goal: Vector3

var _down := false


func _init(to: Vector3) -> void:
	goal = to


## Whether `body` stands where it was to land.
func has_landed(body: HelicopterBody) -> bool:
	return _down and body.on_ground


## What `body` should do now.
func command(body: HelicopterBody) -> HelicopterBody.Command:
	var out := HelicopterBody.Command.new()
	var way := Vector2(goal.x - body.at.x, goal.z - body.at.z)
	var far := way.length()
	var nose := Vector2(-sin(body.heading), -cos(body.heading))
	var speed := minf(CRUISE_MPS, minf(sqrt(2.0 * BRAKING * far), far * 0.55))
	var wish := way.normalized() * speed
	# Up over the place it leaves before it goes.
	wish *= clampf((body.height - 4.0) / 14.0, 0.0, 1.0) if far > SLIDE_M else 1.0
	if far > SLIDE_M:
		var off := nose.angle_to(way)
		out.turn = clampf(-off * 2.0, -1.0, 1.0) * CALM
		var ahead := wish.dot(nose)
		out.ahead = clampf(ahead / HelicopterBody.AHEAD_MPS, 0.0, 1.0) if absf(off) < 1.0 else 0.0
	else:
		var ahead := wish.dot(nose)
		out.ahead = clampf(ahead / (HelicopterBody.AHEAD_MPS if ahead > 0.0 else HelicopterBody.BACK_MPS), -1.0, 1.0)
		out.aside = clampf(wish.dot(Vector2(-nose.y, nose.x)) / HelicopterBody.SIDE_MPS, -1.0, 1.0)
	_down = far < (DOWN_FROM_M * 2.0 if _down else DOWN_FROM_M)
	if _down:
		out.climb = -1.0
		return out
	var ground := body.at.y - body.height
	var high := minf(goal.y + OVER_SPOT_M + maxf(far - 4.0, 0.0) * SLOPE, maxf(ground, goal.y) + CRUISE_M)
	out.climb = clampf((high - body.at.y) / 6.0, -1.0, 1.0) * CALM
	return out
