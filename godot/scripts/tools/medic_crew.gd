# SPDX-License-Identifier: GPL-3.0-or-later

## Two medics and their stretcher (docs/vehicles.md "The medics"): they run from the ambulance or the
## helicopter to whoever is ill, lay them on it and wheel them back, and at the hospital in by the
## door. They leave the machine and enter it through its open rear doors, over its floor. When the machine leaves without them they still lay the patient down, and wait there.
extends Node3D

const DriveGround := preload("res://scripts/tools/drive_ground.gd")
const DriveObstacles := preload("res://scripts/tools/drive_obstacles.gd")
const FootWay := preload("res://scripts/tools/foot_way.gd")
const LoadingBay := preload("res://scripts/tools/loading_bay.gd")
const WalkerBody := preload("res://scripts/tools/walker_body.gd")
const Stretcher := preload("res://assets/models/stretcher/stretcher.glb")

enum Step { AWAY, SEARCHING, OPENING, OUT, LIFTING, WAITING, SEARCHING_BACK, BACK, SHUTTING, ABOARD, SEARCHING_IN, IN, LEFT }

const SEARCH_US := 4000
const RUN_MPS := 4.2
const WHEEL_MPS := 3.0
const LIFT_S := 2.8
# The share of the lift in which the patient steps up to the stretcher's side.
const STEP_UP := 0.4
# The medics' places before and behind the middle of the stretcher, and where it stops short of the patient.
const REACH_M := 1.42
const SHORT_M := 2.2
const BESIDE_M := 0.62
const TURN_RATE := 5.0
const AXLE_M := 0.7
# In the stretcher's frame, its head at +z: the feet of who lies on it.
const FEET := Vector3(0.0, 0.88, -0.86)
const PULL := -0.45
const PUSH := 0.72
const RED := Color(0.72, 0.07, 0.05)
const NAVY := Color(0.07, 0.09, 0.15)
# In and out of the machine.
const LOADING_MPS := 1.5
# The bed's frame over its wheels, how far the folded legs keep of that, and how much lower than the
# machine's floor the raised bed's wheels would hang.
const FRAME_M := 0.67
const FOLDED := 0.4
const RAISED_M := 0.38
# How fast a back bends, radians a second.
const BOW_RATE := 2.2
# The looks give each medic his hair.
const LOOKS: Array[float] = [0.231, 0.688]

static var _dress: Dictionary[int, ShaderMaterial] = {}

var step := Step.AWAY
## No way was found from the patient to the machine where it stands.
var no_way := false
## Whether that is because something stands right behind the machine.
var no_room := false
## A DriveTaxi.Person.
var patient: RefCounted
## How far the machine's rear doors are open, by its owner.
var doors_open := 0.0
## The bay of the machine they come from and go to. Set before fetch() and bring_by().
var bay: LoadingBay

var _simulation: Node
var _obstacles: DriveObstacles
var _agents: Node
var _medics: Array[MultiMeshInstance3D] = []
var _phases: Array[float] = [0.26, 0.26]
var _facing: Array[float] = [0.0, 0.0]
var _stretcher: Node3D
var _blanket: Node3D
var _legs: Node3D
var _coats: Array[ShaderMaterial] = []
var _bows: Array[float] = [0.0, 0.0]

var _doors := PackedVector3Array()
var _keep_off: Array[FootWay.KeepOff] = []
var _detour := 15.0
# Whether the way out of the machine is still to be looked at.
var _is_new_place := false
var _way: FootWay
# What follows once the doors are open.
var _then := Step.OUT
var _onward := PackedVector3Array()
# Whether the machine stands where the way out began.
var _same_place := false

var _line := PackedVector3Array()
var _along := PackedFloat32Array()
var _far := 0.0
var _at := Vector3.ZERO
# The way the stretcher's feet end points; it travels head first when `_turned`.
var _yaw := 0.0
var _turned := false
var _pace := 0.0
var _lifted := 0.0
var _stood := Transform3D.IDENTITY


func _init(simulation: Node, obstacles: DriveObstacles, agents: Node) -> void:
	_simulation = simulation
	_obstacles = obstacles
	_agents = agents
	visible = false


func _ready() -> void:
	_stretcher = Stretcher.instantiate()
	add_child(_stretcher)
	_blanket = _stretcher.find_child("blanket*", true, false)
	_legs = _stretcher.find_child("legs*", true, false)
	for i in 2:
		var figure := MultiMeshInstance3D.new()
		figure.multimesh = MultiMesh.new()
		figure.multimesh.transform_format = MultiMesh.TRANSFORM_3D
		figure.multimesh.use_custom_data = true
		var type: int = WalkerBody.PEOPLE[0]["type"]
		if _agents != null and _agents.walker_mmis.has(type):
			var drawn: MultiMeshInstance3D = _agents.walker_mmis[type]
			figure.multimesh.mesh = drawn.multimesh.mesh
			# Each bends his own back.
			_coats.append(_dressed(type, drawn.material_override).duplicate())
			figure.material_override = _coats[i]
		figure.multimesh.instance_count = 1
		add_child(figure)
		_medics.append(figure)


# The city's walker in the medics' red and navy, with the run.
static func _dressed(type: int, city: ShaderMaterial) -> ShaderMaterial:
	if not _dress.has(type):
		var own := city.duplicate() as ShaderMaterial
		var clip := Image.load_from_file(ProjectSettings.globalize_path(WalkerBody.PEOPLE[0]["run"]))
		if clip == null:
			push_error("The run is missing: %s" % WalkerBody.PEOPLE[0]["run"])
		else:
			own.set_shader_parameter("run_texture", ImageTexture.create_from_image(clip))
		own.set_shader_parameter("uniform_top", RED)
		own.set_shader_parameter("uniform_trousers", NAVY)
		_dress[type] = own
	return _dress[type]


## The machine stands at its `bay`: the crew fetches `who`. `no_way` is
## set where they cannot get there on foot.
func fetch(who: RefCounted, keep_off: Array[FootWay.KeepOff],
		detour: float, known: FootWay = null) -> void:
	patient = who
	_doors = bay.doors()
	_keep_off = keep_off
	_detour = detour
	no_way = false
	no_room = false
	_is_new_place = true
	if step == Step.AWAY:
		_begin_search(patient.at, known)
		step = Step.SEARCHING


## Whether the machine's rear doors are to be open for them.
func wants_doors() -> bool:
	return bay != null and (step in [Step.OPENING, Step.OUT, Step.LIFTING, Step.WAITING, Step.SEARCHING_BACK, Step.BACK]
		or step in [Step.IN, Step.LEFT] and _far < bay.lip_z - bay.middle.z + 4.5)


## Whether one of them or the stretcher is in the doorway.
func in_doorway() -> bool:
	return bay != null and (step in [Step.OPENING, Step.SHUTTING]
		or step in [Step.OUT, Step.LIFTING, Step.BACK, Step.IN, Step.LEFT] and bay.is_in_doorway(_at))


## The machine left without them.
func leave() -> void:
	_doors = PackedVector3Array()
	_same_place = false
	bay = null
	match step:
		Step.SEARCHING:
			_way = null
			step = Step.AWAY
		Step.SEARCHING_BACK, Step.BACK:
			_way = null
			_pace = 0.0
			step = Step.WAITING
			_show_all(true)


## Brings `who` out of the machine, by the way that `search` is looking for from beside it and by
## `onward` from its end, and in by the door there. Without `search` they stay beside the machine.
func bring_by(who: RefCounted, search: FootWay, onward := PackedVector3Array()) -> void:
	patient = who
	_lifted = 1.0
	_onward = onward
	_way = search
	if search == null:
		var line := bay.way_out(bay.open_doors(_obstacles)[0])
		line.append(line[-1] + (line[-1] - line[-2]).normalized() * 3.0)
		_set_out(line, Step.LEFT)
	else:
		step = Step.SEARCHING_IN


## Whether the crew has the patient, who is drawn here from then on.
func holds(who: RefCounted) -> bool:
	return who == patient and (step >= Step.LIFTING or _lifted >= 1.0)


## Whether they have gone in.
func is_done() -> bool:
	return step == Step.IN and _far > _along[-1] + REACH_M


func position_now() -> Vector3:
	return _at


func _begin_search(from: Vector3, known: FootWay = null) -> void:
	_way = FootWay.new(_simulation, _obstacles, from, _doors, _keep_off, _detour)
	_way.know(known)


# One step of the search: whether it is done.
func _search() -> bool:
	var reach := 0.0
	for goal in _way._goals:
		reach = maxf(reach, _way._start.distance_to(goal))
	var middle := _way._start.lerp(_way._goals[0], 0.5)
	if not _obstacles.read_round(Vector2(middle.x, middle.z), reach * 0.5 + 12.0):
		return false
	if _is_new_place:
		_is_new_place = false
		var open := bay.open_doors(_obstacles)
		no_room = open.is_empty()
		if no_room:
			return true
		if open.size() < _doors.size():
			_doors = open
			var known := _way
			_begin_search(known._start, known)
	return _way.search(SEARCH_US)


func advance(delta: float) -> void:
	match step:
		Step.SEARCHING:
			if not _search():
				return
			var line := _found()
			if line.is_empty():
				step = Step.AWAY
				no_way = true
				return
			line.reverse()
			_same_place = true
			_set_out(line, Step.OUT)
		Step.OPENING:
			if doors_open >= 0.95:
				step = _then
		Step.OUT:
			_travel(delta, _pace_here(RUN_MPS), _along[-1] - SHORT_M)
			if _far >= _along[-1] - SHORT_M - 0.01:
				_begin_lift()
		Step.LIFTING:
			_pace = 0.0
			_lifted = minf(_lifted + delta / LIFT_S, 1.0)
			if _lifted >= 1.0:
				step = Step.WAITING
		Step.WAITING:
			_pace = 0.0
			patient.at = _at
			if _same_place:
				_line.reverse()
				_go_back(_line, _along[-1] - _far)
			elif not _doors.is_empty() and not no_way:
				_begin_search(_at)
				step = Step.SEARCHING_BACK
		Step.SEARCHING_BACK:
			if _search():
				var line := _found()
				if line.is_empty():
					step = Step.WAITING
					no_way = true
				else:
					_go_back(line, 0.0)
		Step.BACK:
			_travel(delta, _pace_here(WHEEL_MPS), _along[-1])
			patient.at = _at
			if _far >= _along[-1] - 0.01:
				step = Step.SHUTTING
		Step.SHUTTING:
			_pace = 0.0
			if doors_open <= 0.02:
				_go_aboard()
		Step.SEARCHING_IN:
			if _search():
				var line := _from_bay(_way.points)
				var stay := _way.points.is_empty() and _onward.is_empty()
				_way = null
				_set_out(line, Step.LEFT if stay else Step.IN)
		Step.IN:
			_travel(delta, _pace_here(WHEEL_MPS), INF)
		Step.LEFT:
			_travel(delta, _pace_here(WHEEL_MPS), _along[-1] - REACH_M)
	if step > Step.SEARCHING and step not in [Step.ABOARD, Step.SEARCHING_IN]:
		_draw(delta)


# The way found, on into the machine; empty where there is none.
func _found() -> PackedVector3Array:
	var line := _way.points
	_way = null
	if not line.is_empty():
		var inward := bay.way_out(line[-1])
		inward.reverse()
		line.append_array(inward.slice(1))
	return line


# From the bay by the way found, or else round the machine, and onward.
func _from_bay(found: PackedVector3Array) -> PackedVector3Array:
	var line := bay.way_out(_way._start)
	if found.size() > 1:
		line.append_array(found.slice(1))
	elif not _onward.is_empty():
		var corners := bay.round_it(_onward[0])
		corners.reverse()
		line.append_array(corners)
		line.append(_onward[0])
	else:
		line.append(line[-1] + (line[-1] - line[-2]).normalized() * 3.0)
	line.append_array(_onward.slice(1))
	return line


func _set_out(line: PackedVector3Array, how: Step) -> void:
	_go(line, how)
	_then = how
	step = Step.OPENING


func _go_aboard() -> void:
	step = Step.ABOARD
	_show_all(false)
	patient.figure.visible = false


# Slower through the doorway.
func _pace_here(pace: float) -> float:
	if bay == null:
		return pace
	return lerpf(LOADING_MPS, pace, smoothstep(bay.lip_z + 0.6, bay.lip_z + 2.4, _behind(_at)))


func _behind(at: Vector3) -> float:
	return INF if bay == null else bay.behind(at)


func _go(line: PackedVector3Array, how: Step) -> void:
	_bows.fill(bay.bow_inside)
	_measure(line)
	_far = 0.0
	_turned = false
	step = how
	visible = true
	_at = _on_line(0.0)
	_yaw = _yaw_of(_ahead())
	_facing = [_yaw, _yaw]


func _go_back(line: PackedVector3Array, from: float) -> void:
	_measure(line)
	_far = from
	# Whichever end is nearer the way leads.
	_turned = absf(angle_difference(_yaw, _yaw_of(_ahead()))) > PI * 0.5
	step = Step.BACK


func _measure(line: PackedVector3Array) -> void:
	_line = line
	_along = PackedFloat32Array([0.0])
	for i in range(1, line.size()):
		_along.append(_along[-1] + maxf(Vector2(line[i].x - line[i - 1].x, line[i].z - line[i - 1].z).length(), 0.001))


# The point so far along, straight on past either end.
func _on_line(far: float) -> Vector3:
	var i := 1
	while i < _along.size() - 1 and _along[i] < far:
		i += 1
	var share := (far - _along[i - 1]) / (_along[i] - _along[i - 1])
	return _line[i - 1] + (_line[i] - _line[i - 1]) * share


func _ahead() -> Vector3:
	return _on_line(_far + 1.0) - _on_line(maxf(_far - 0.6, 0.0))


static func _yaw_of(way: Vector3) -> float:
	return atan2(-way.x, -way.z)


func _travel(delta: float, pace: float, until: float) -> void:
	var was := _far
	_pace = lerpf(_pace, pace, 1.0 - exp(-4.0 * delta))
	_far = maxf(minf(_far + _pace * delta, until), was)
	if delta > 0.0:
		_pace = (_far - was) / delta
	var next := _on_line(_far)
	next.y = _floor(next, _at.y if was > 0.0 else next.y)
	_at = next
	var wanted := _yaw_of(_ahead()) + (PI if _turned else 0.0)
	_yaw = lerp_angle(_yaw, wanted, 1.0 - exp(-TURN_RATE * delta))


func _floor(at: Vector3, near_y: float) -> float:
	if bay != null and _behind(at) < bay.lip_z + 0.4:
		var place := bay.at.affine_inverse() * at
		return (bay.at * Vector3(place.x, 0.0, place.z)).y
	return maxf(DriveGround.height(_simulation, Vector2(at.x, at.z), near_y),
		_obstacles.roof_below(Vector3(at.x, near_y + DriveGround.STEP_UP_M, at.z)))


func _begin_lift() -> void:
	step = Step.LIFTING
	_lifted = 0.0
	_stood = Transform3D(Basis(Vector3.UP, patient.facing), patient.at)


# --- Drawing ---------------------------------------------------------------------------------

func _show_all(on: bool) -> void:
	_stretcher.visible = on
	for medic in _medics:
		medic.visible = on


func _draw(delta: float) -> void:
	var feet := Vector3(-sin(_yaw), 0.0, -cos(_yaw))
	# On the slope between its axles.
	var fore := _at + feet * AXLE_M
	var aft := _at - feet * AXLE_M
	fore.y = _floor(fore, _at.y)
	aft.y = _floor(aft, _at.y)
	var slope := fore - aft
	slope.y = clampf(slope.y, -0.8, 0.8)
	var bed := Transform3D(Basis.looking_at(slope.normalized()), Vector3(_at.x, (fore.y + aft.y) * 0.5, _at.z))
	# At the machine the legs fold up while the medics hold the bed, which slides in over the floor.
	var behind := _behind(_at)
	var fold := 0.0 if bay == null else 1.0 - smoothstep(bay.lip_z + 1.05, bay.lip_z + 1.9, behind)
	if fold > 0.0:
		bed.origin.y += (bay.deck_m - RAISED_M) * fold
	if _legs != null:
		var left := lerpf(1.0, FOLDED, fold)
		_legs.scale.y = left
		_legs.position.y = FRAME_M * (1.0 - left)
	_stretcher.transform = bed
	_stretcher.visible = true
	if _blanket != null:
		_blanket.visible = _lifted > 0.85
	var going := step in [Step.OUT, Step.BACK, Step.IN, Step.LEFT] and _pace > 0.05
	var reach_m := REACH_M if bay == null else lerpf(bay.reach_m, REACH_M, smoothstep(bay.middle.z, bay.lip_z - 0.3, behind))
	for i in 2:
		# The first at the feet end.
		var end := 1.0 if i == 0 else -1.0
		var leads := (i == 0) != _turned
		var at := _at + feet * end * reach_m
		at.y = _floor(at, _at.y)
		var inside := _behind(at)
		if bay != null:
			at.y += bay.step_up(inside)
		_bows[i] = move_toward(_bows[i], 0.0 if bay == null else bay.bow(inside), BOW_RATE * delta)
		if i < _coats.size():
			_coats[i].set_shader_parameter("bow", _bows[i])
		var to_bed := _yaw + (PI if i == 0 else 0.0)
		# Against the bulkhead he turns round to the patient.
		var wanted := _yaw + (PI if _turned else 0.0) if going and inside > (0.9 if bay == null else bay.middle.z) else to_bed
		_facing[i] = lerp_angle(_facing[i], wanted, 1.0 - exp(-8.0 * delta))
		var running := smoothstep(WalkerBody.RUN_FROM_MPS, WalkerBody.RUN_FULL_MPS, _pace)
		var stride: float = lerpf(WalkerBody.PEOPLE[0]["stride_m"] * WalkerBody.WALK_REACH, WalkerBody.RUN_STRIDE_M, running)
		_phases[i] = fposmod(_phases[i] + _pace * delta / stride, 1.0)
		var arms := PULL if leads and going else PUSH
		var reach := minf(_pace / WalkerBody.WALK_MPS, 1.0) * WalkerBody.WALK_REACH - 1.0
		# The models face +Z.
		_medics[i].multimesh.set_instance_transform(0, Transform3D(Basis(Vector3.UP, _facing[i] + PI), at))
		_medics[i].multimesh.set_instance_custom_data(0, Color(_phases[i], LOOKS[i], -1.0 - arms,
			1.0 + running if running > 0.001 else reach))
		_medics[i].visible = _is_out(REACH_M if leads else -REACH_M)
	if step >= Step.LIFTING or _lifted >= 1.0:
		_draw_patient(bed)


# Whether what is `ahead` of the stretcher's middle has not gone in by the door yet.
func _is_out(ahead: float) -> bool:
	return step != Step.IN or _far + ahead <= _along[-1]


# First on foot to the stretcher's side, then down onto it.
func _draw_patient(bed: Transform3D) -> void:
	var lying := bed * Transform3D(Basis(Vector3.LEFT, Vector3.BACK, Vector3.UP), FEET)
	var pose := lying
	var phase := 0.26
	var stands := -1.0
	if _lifted < 1.0:
		var side := 1.0 if bed.basis.x.dot(_stood.origin - bed.origin) >= 0.0 else -1.0
		var beside := bed.origin + bed.basis.x * side * BESIDE_M + bed.basis.z * 0.1
		beside.y = _floor(beside, bed.origin.y)
		var way := beside - _stood.origin
		if _lifted < STEP_UP:
			var share := smoothstep(0.0, 1.0, _lifted / STEP_UP)
			pose = Transform3D(Basis(Vector3.UP, atan2(way.x, way.z)), _stood.origin + way * share)
			phase = fposmod(way.length() * share / 1.4, 1.0)
			stands = -0.4
		else:
			var share := smoothstep(0.0, 1.0, (_lifted - STEP_UP) / (1.0 - STEP_UP))
			# Their back to the stretcher.
			var up := Transform3D(Basis(Vector3.UP, atan2(bed.basis.x.x * side, bed.basis.x.z * side)), beside)
			pose = up.interpolate_with(lying, share)
			pose.origin.y += 0.25 * sin(share * PI)
	pose.basis = pose.basis.orthonormalized().scaled_local(Vector3.ONE * patient.size)
	patient.figure.visible = _is_out(0.0)
	patient.figure.multimesh.set_instance_transform(0, pose)
	patient.figure.multimesh.set_instance_custom_data(0, Color(phase, patient.look, 0.0, stands))
