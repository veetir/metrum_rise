# SPDX-License-Identifier: GPL-3.0-or-later

## A person seen from near (docs/vehicles.md "People from near"): the player on foot and the medics.
## One skinned mesh whose bones `pose` sets from the model's own clips, mixed by how they move. The
## clips: `stand`, `walk` and `run`, which begin as the left foot lands, `wave`, and the arms that
## `push` or `pull` a stretcher. `act` plays the ones that lead somewhere: `board` into a car's back seat
## and `lie` down on a stretcher, each also from the other side (`_left`).
extends Node3D

const PersonShader := preload("res://scripts/shaders/person_near.gdshader")

const SKIN := Color(0.88, 0.70, 0.61)
const SAND := Color(0.50, 0.40, 0.28)
const BROWN := Color(0.25, 0.17, 0.12)
const BLOND := Color(0.70, 0.58, 0.40)
const RED := Color(0.72, 0.12, 0.10)
const NAVY := Color(0.14, 0.17, 0.25)
## The pieces a vertex can be of, in the order of the models' UV, and their colours unless told otherwise.
const PIECES: Dictionary[String, Color] = {
	"skin": SKIN, "top": Color(0.24, 0.32, 0.42), "layer": Color(0.80, 0.79, 0.76),
	"trousers": Color(0.25, 0.30, 0.38), "shoes": Color(0.17, 0.16, 0.16), "sole": Color(0.80, 0.79, 0.76),
	"hair": SAND, "white": Color(0.78, 0.76, 0.74), "iris": Color(0.40, 0.47, 0.52),
	"pupil": Color(0.03, 0.03, 0.03), "band": Color(0.78, 0.80, 0.74), "trim": Color(0.10, 0.10, 0.11)}
## The models, what they wear, and the ground a cycle of the whole walk and of the run covers, metres.
const FIGURES: Dictionary[String, Dictionary] = {
	"man": {"walk_m": 1.5, "run_m": 3.1, "wears": {"top": Color(0.27, 0.34, 0.30)}},
	"woman": {"walk_m": 1.41, "run_m": 2.9, "wears": {"top": Color(0.60, 0.50, 0.38),
		"trousers": Color(0.13, 0.17, 0.25), "layer": Color(0.30, 0.33, 0.40), "hair": BLOND}},
	"officer": {"walk_m": 1.5, "run_m": 3.1, "wears": {"top": Color(0.13, 0.16, 0.23),
		"trousers": Color(0.10, 0.12, 0.17), "shoes": Color(0.09, 0.09, 0.09), "sole": Color(0.08, 0.08, 0.08),
		"band": Color(0.90, 0.91, 0.88), "trim": Color(0.09, 0.10, 0.13)}},
	"medic_man": {"walk_m": 1.5, "run_m": 3.1, "wears": {"top": RED, "trousers": NAVY, "hair": BROWN}},
	"medic_woman": {"walk_m": 1.41, "run_m": 2.9, "wears": {"top": RED, "trousers": NAVY}}}
const ARM_R: Array[String] = ["clav_R", "arm_R", "fore_R", "hand_R", "fing_R"]
const ARM_L: Array[String] = ["clav_L", "arm_L", "fore_L", "hand_L", "fing_L"]
# A bent back's share in the loins; the rest is in the chest.
const LOINS := 0.6
# How fast hands go to a stretcher and leave it, 1/s.
const GRIP_RATE := 5.0


# One of a model's clips by the skeleton's bones: the track of each bone's turn, -1 where it rests.
class Clip:
	var animation: Animation
	var turns: PackedInt32Array
	var hips := -1

	func _init(from: Animation, skeleton: Skeleton3D) -> void:
		animation = from
		turns.resize(skeleton.get_bone_count())
		turns.fill(-1)
		for track in from.get_track_count():
			var bone := skeleton.find_bone(from.track_get_path(track).get_concatenated_subnames())
			if bone < 0:
				continue
			if from.track_get_type(track) == Animation.TYPE_ROTATION_3D:
				turns[bone] = track
			elif from.track_get_type(track) == Animation.TYPE_POSITION_3D and skeleton.get_bone_name(bone) == "hips":
				hips = track

	func turn(bone: int, share: float, rest: Quaternion) -> Quaternion:
		return rest if turns[bone] < 0 else animation.rotation_track_interpolate(turns[bone], share * animation.length)

	func lift(share: float, rest: Vector3) -> Vector3:
		return rest if hips < 0 else animation.position_track_interpolate(hips, share * animation.length)


var figure := ""

var _model: Node3D
var _skeleton: Skeleton3D
var _mesh: MeshInstance3D
var _clips: Dictionary[String, Clip] = {}
var _mouth := -1
var _right: Array[int] = []
var _arms: Array[int] = []
var _loins := -1
var _chest := -1
var _hips := -1
var _grip := 0.0
var _pushes := true
var _rested := 0.0


## `wears` replaces colours of `FIGURES`.
func _init(which: String, wears: Dictionary = {}) -> void:
	figure = which
	_model = (load("res://assets/models/people/%s.glb" % which) as PackedScene).instantiate()
	add_child(_model)
	_skeleton = _model.find_children("*", "Skeleton3D", true, false)[0]
	_mesh = _model.find_children("*", "MeshInstance3D", true, false)[0]
	var player: AnimationPlayer = _model.find_children("*", "AnimationPlayer", true, false)[0]
	for clip in player.get_animation_list():
		_clips[clip] = Clip.new(player.get_animation(clip), _skeleton)
	# `pose` sets the bones.
	player.active = false
	_mouth = _mesh.find_blend_shape_by_name("shout")
	for bone in ARM_R:
		_right.append(_skeleton.find_bone(bone))
	_arms.assign(_right)
	for bone in ARM_L:
		_arms.append(_skeleton.find_bone(bone))
	_loins = _skeleton.find_bone("spine")
	_chest = _skeleton.find_bone("chest")
	_hips = _skeleton.find_bone("hips")
	var colours := PackedColorArray()
	for piece in PIECES:
		colours.append(wears.get(piece, FIGURES[which]["wears"].get(piece, PIECES[piece])))
	var material := ShaderMaterial.new()
	material.shader = PersonShader
	material.set_shader_parameter("colours", colours)
	_mesh.material_override = material


## Seen through by `share`: 1 is gone.
func fade(share: float) -> void:
	_mesh.transparency = share
	_mesh.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF if share > 0.4 \
		else GeometryInstance3D.SHADOW_CASTING_SETTING_ON


## The ground a cycle of the legs covers at this mix of walk and run.
func stride_m(walking: float, running: float) -> float:
	return lerpf(FIGURES[figure]["walk_m"] * walking, FIGURES[figure]["run_m"], running)


## The pose after `delta` seconds: `phase` of the legs' cycle, the share of the whole walk in it
## (0 stands) and of the run, and how far the right arm is up and the mouth open, each 0 to 1.
## `hold` is 1 for hands that push a stretcher, -1 for hands that pull it behind and 0 for free ones;
## `bow` how far the back is bent, radians; `ache` how far the hands are on the stomach. O(bones).
func pose(delta: float, phase: float, walking: float, running: float, arm := 0.0, mouth := 0.0,
		hold := 0, bow := 0.0, ache := 0.0) -> void:
	_rested = fposmod(_rested + delta, 60.0)
	var stand := _clips["stand"]
	var breath := fposmod(_rested / 5.0, 1.0)
	var steps: Array[Clip] = [_clips["walk"], _clips["run"]]
	for bone in _skeleton.get_bone_count():
		var rest := _skeleton.get_bone_rest(bone).basis.get_rotation_quaternion()
		var turn := stand.turn(bone, breath, rest)
		if walking > 0.0:
			turn = turn.slerp(steps[0].turn(bone, phase, rest), walking)
		if running > 0.0:
			turn = turn.slerp(steps[1].turn(bone, phase, rest), running)
		_skeleton.set_bone_pose_rotation(bone, turn)
	var hips := _skeleton.get_bone_rest(_hips).origin
	_skeleton.set_bone_pose_position(_hips, stand.lift(breath, hips).lerp(
		steps[0].lift(phase, hips), walking).lerp(steps[1].lift(phase, hips), running))
	if arm > 0.0:
		_mix(_right, _clips["wave"], fposmod(_rested / 0.45, 1.0), arm)
	if ache > 0.0:
		_mix(_arms, _clips["ache"], 0.0, ache)
	if hold != 0:
		_pushes = hold > 0
	_grip = move_toward(_grip, float(hold != 0), GRIP_RATE * delta)
	if _grip > 0.0:
		_mix(_arms, _clips["push" if _pushes else "pull"], 0.0, smoothstep(0.0, 1.0, _grip))
	if bow != 0.0:
		_bend(_loins, bow * LOINS)
		_bend(_chest, bow * (1.0 - LOINS))
	if _mouth >= 0:
		_mesh.set_blend_shape_value(_mouth, mouth)


## The pose at `share` of the clip `which`, whose own frame is the seat's or the stretcher's. Its first
## moments grow out of the pose there was unless it loops. O(bones).
func act(which: String, share: float, looping := false) -> void:
	var clip := _clips[which]
	var full := 1.0 if looping else smoothstep(0.0, 0.1, share)
	for bone in _skeleton.get_bone_count():
		var turn := clip.turn(bone, share, _skeleton.get_bone_rest(bone).basis.get_rotation_quaternion())
		_skeleton.set_bone_pose_rotation(bone, _skeleton.get_bone_pose_rotation(bone).slerp(turn, full) if full < 1.0 else turn)
	_skeleton.set_bone_pose_position(_hips, clip.lift(share, _skeleton.get_bone_rest(_hips).origin))


## Centre of the grip in figure space after posing.
func grip(right: bool) -> Vector3:
	var bone := _right[-1] if right else _arms[-1]
	return _model.transform * _skeleton.transform * _skeleton.get_bone_global_pose(bone).origin


func _mix(bones: Array[int], clip: Clip, share: float, amount: float) -> void:
	for bone in bones:
		var rest := _skeleton.get_bone_rest(bone).basis.get_rotation_quaternion()
		_skeleton.set_bone_pose_rotation(bone, _skeleton.get_bone_pose_rotation(bone).slerp(clip.turn(bone, share, rest), amount))


# Forward: the figures face +Z.
func _bend(bone: int, angle: float) -> void:
	_skeleton.set_bone_pose_rotation(bone, Quaternion(Vector3.RIGHT, angle) * _skeleton.get_bone_pose_rotation(bone))
