# SPDX-License-Identifier: GPL-3.0-or-later

## How the right stick turns the view, the same in a car, in the air and on foot: finely near the
## middle, and gathering speed instead of leaping off.
extends RefCounted

# How much finer a small push is, and how fast the view gathers speed, 1/s.
const FINENESS := 2.0
const EASE := 3.2
# Let go, a view that stays where it is stops this fast, 1/s.
const STOP := 25.0

var _speed := Vector2.ZERO


## A stick's push made finer near the middle, its way kept.
static func bend(stick: Vector2) -> Vector2:
	stick = stick.limit_length(1.0)
	return stick * pow(stick.length(), FINENESS - 1.0)


func reset() -> void:
	_speed = Vector2.ZERO


## The view on its way from `at` to `goal`, starting and arriving gently: a spring at its critical
## damping, exact at any step.
func towards(at: Vector2, goal: Vector2, delta: float) -> Vector2:
	var off := at - goal
	var drift := (_speed + off * EASE) * delta
	var fade := exp(-EASE * delta)
	_speed = (_speed - drift * EASE) * fade
	return goal + (off + drift) * fade


## The turn of one step for a view that goes on turning while the stick is held, at most `rate` rad/s.
func turning(stick: Vector2, rate: Vector2, delta: float) -> Vector2:
	var wanted := bend(stick) * rate
	_speed = _speed.lerp(wanted, 1.0 - exp(-(EASE if wanted.length() > _speed.length() else STOP) * delta))
	return _speed * delta
