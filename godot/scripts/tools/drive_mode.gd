# SPDX-License-Identifier: GPL-3.0-or-later

## Drive mode (docs/vehicles.md "Drive mode"): Tools > Drive, a click on a road puts a car there,
## and the player drives it from behind until Esc. A view only: the car is not in the simulation,
## so traffic does not see it and it drives through traffic, and no save holds it. Deep water, the
## world's edge and what `drive_obstacles.gd` reads stop it.
##
## Gamepad: the bottom button or right trigger accelerates, the left button or left trigger brakes
## and then reverses, the left stick steers, the right shoulder is the handbrake, the right stick
## looks round, a press on it looks back, left and right on the pad are the indicators, up and down
## the camera's distance, the top button opens the car menu, Start leaves. In the menu the pad or
## left stick moves and the bottom, right or top button closes it.
## Keyboard and mouse: W/S/A/D or the arrows, Space the handbrake, C the car menu, Q/E the
## indicators, the wheel the distance, a middle-button drag looks round, Esc leaves. Comma and
## period keep the simulation's speed controls.
##
## Handling is an arcade model, not tyre physics. The car has a heading and a direction of travel;
## the angle between them is the slip. With grip the travel snaps to the heading. The handbrake in
## a bend breaks the grip, and then the stick sets the slip itself while the accelerator holds it.
##
## The camera stays the game's CameraNode, so the terrain, road and vegetation streaming follow the
## drive; its own ground clearance is off meanwhile, because it would snap to every kerb.
##
## Rust methods called: get_vehicle_catalogue(), intersect_world_surface(), hover_world_surface(),
## get_world_surface_height(), get_camera_water_surface_at(), get_hovered_edge(),
## get_edge_geometry_3d(), get_edge_width(), get_terrain_world_size()
extends Node3D

const VehicleResources := preload("res://scripts/renderers/vehicle_resources.gd")
const VehicleHeadlights := preload("res://scripts/renderers/vehicle_headlights.gd")
const VehicleLamps := preload("res://scripts/renderers/vehicle_lamps.gd")
const SceneLighting := preload("res://scripts/core/scene_lighting.gd")
const UIStyle := preload("res://scripts/ui/ui_style.gd")
const CarMenu := preload("res://scripts/ui/car_menu.gd")
const DriveObstacles := preload("res://scripts/tools/drive_obstacles.gd")
const TyreMarks := preload("res://scripts/tools/tyre_marks.gd")

enum State { OFF, PLACING, DRIVING }

# After the input manager (-300), before the camera settles (-200).
const PROCESS_PRIORITY := -250

# Cars up to CAR_LENGTH_M; a longer vehicle is a truck: slower, lazier, seen from farther back.
const CAR_LENGTH_M := 6.0
const CAR_TOP_SPEED_MPS := 50.0
const TRUCK_TOP_SPEED_MPS := 25.0
const REVERSE_SPEED_MPS := 9.0
const CAR_ACCELERATION := 8.5
const TRUCK_ACCELERATION := 2.4
const CAR_BRAKING := 15.0
const TRUCK_BRAKING := 8.0
# The sideways acceleration a bend can take with grip, and while sliding.
const CAR_GRIP := 36.0
const TRUCK_GRIP := 9.0
const CAR_SLIDE_GRIP := 14.0
const TRUCK_SLIDE_GRIP := 6.0
const ROLLING_DRAG := 1.5
# The tightest bend, at low speed.
const CAR_TURN_RADIUS := 4.5
const TRUCK_TURN_RADIUS := 9.0
# The fastest turn with grip, rad/s, and how much tighter it gets off the accelerator.
const MAX_TURN_RATE := 1.9
const LIFT_BITE := 1.25
# What a full-lock bend costs, 1/s.
const BEND_DRAG := 0.12
const MAX_STEER := 0.6
const STEER_RATE := 7.0
# How fast the car takes up a new rate of turn, and its travel the heading, 1/s. The travel lags,
# so the nose points into the bend first.
const YAW_RESPONSE := 14.0
const GRIP_RATE := 8.0
# Drifting: the slip at full stick, with and without the handbrake, the slip kept with the stick
# let go, and how fast the slip follows the stick, 1/s.
const DRIFT_SLIP := 0.72
const HANDBRAKE_SLIP := 0.95
const DRIFT_HOLD := 0.14
const DRIFT_RATE := 3.2
const DRIFT_MIN_SPEED := 6.0
# How fast the tyres let go and bite again, 1/s.
const SLIDE_RATE := 9.0
const BITE_RATE := 2.8
const HANDBRAKE_BRAKING := 6.0
const DRIFT_DRAG := 0.2
# A crash: the share of the speed into a wall that comes back, and the scrape along it, 1/s.
const BOUNCE := 0.25
const SCRAPE_DRAG := 0.8
const SCRAPE_TURN_RATE := 5.0
# What a knocked-over sign costs.
const SIGN_SPEED_LOSS := 0.06
const DYNAMICS_STEP := 1.0 / 120.0
# The farthest the car moves between two looks at what it hits.
const MOVE_M := 0.6
# The slip from which a sliding tyre marks the road, and a mark's width.
const MARK_SLIP := 0.12
const MARK_WIDTH_M := 0.22
const STICK_DEADZONE := 0.15
# A common USB pad (2563:0575, "PS3/PC Gamepad") that the engine doesn't know on macOS. It is read
# directly only with SDL_JOYSTICK_MFI=0; Apple's controller layer hides its identity.
const PS3_PC_PAD := "030033dd632500007505000000020000,PS3/PC Gamepad,a:b1,b:b2,x:b0,y:b3," \
		+ "leftshoulder:b4,rightshoulder:b5,lefttrigger:b6,righttrigger:b7,back:b8,start:b9," \
		+ "leftstick:b10,rightstick:b11,guide:b12,dpup:h0.1,dpright:h0.2,dpdown:h0.4,dpleft:h0.8," \
		+ "leftx:a0,lefty:a1,rightx:a2,righty:a3,platform:Mac OS X,"
const GRAVITY := 9.81
# A surface this far above the car is a deck or a hillside over it, not a kerb to climb.
const STEP_UP_M := 1.0
const DEEP_WATER_M := 0.5
# How fast the body settles on the ground under its wheels, and the camera behind the car, 1/s.
const SETTLE_RATE := 14.0
const CAMERA_TURN_RATE := 4.5
const CAMERA_HEIGHT_RATE := 6.0

# The camera aims at this share of the vehicle's height, from this many lengths behind.
const AIM_HEIGHT := 0.9
const CAMERA_LENGTHS := 1.6
const CAMERA_PITCH := -0.2
const CAMERA_CLEARANCE_M := 0.7
const NEAR_M := 3.5
const FAR_M := 40.0

# INSTANCE_CUSTOM.z (vehicle_body.gdshader).
const LIGHTS_ON := 1
const BRAKE := 2
const INDICATOR_LEFT := 4
const INDICATOR_RIGHT := 8
const REVERSE := 16

var simulation_node: Node
var input_manager: Node
var state := State.OFF

var speed := 0.0
var heading := 0.0
var steer := 0.0
# Where the car moves, how fast it turns (rad/s) and how far its tyres have let go (0 to 1).
var travel := 0.0
var yaw_rate := 0.0
var slide := 0.0
var car_position := Vector3.ZERO

var _resources := VehicleResources.new()
var _car: MultiMeshInstance3D
var _light: SpotLight3D
# Length, width and height, and the axles' distances ahead of and behind the car's origin.
var _size := Vector3(4.5, 1.8, 1.45)
var _front_axle := 1.3
var _rear_axle := 1.3
var _wheel_base := 2.6
var _top_speed := CAR_TOP_SPEED_MPS
var _acceleration := CAR_ACCELERATION
var _brake_rate := CAR_BRAKING
var _grip := CAR_GRIP
var _slide_grip := CAR_SLIDE_GRIP
var _turn_radius := CAR_TURN_RADIUS
var _track := 1.5
var _wheel_radius := 0.31
var _look := 0
var _built_revision := -1
var _paint := 0
var _indicators := 0
var _menu: CarMenu
var _stick_held := false
var _look_back := false
var _stick_look := false
var _wait_for_release := false
var _roll := 0.0
var _pitch := 0.0
var _lean := 0.0
var _fall := 0.0
var _braking := false
var _drifting := false
var _handbrake := false
var _sway := 0.0
var _marks: TyreMarks
var _obstacles := DriveObstacles.new()
var _look_yaw := 0.0
var _look_pitch := 0.0
var _camera_yaw := 0.0
var _camera_y := 0.0
var _distance := 7.0
var _view_before := PackedFloat32Array()
var _hidden: Array[Node] = []
var _hud: CanvasLayer
var _speed_label: Label


func _ready() -> void:
	process_priority = PROCESS_PRIORITY
	Input.add_joy_mapping(PS3_PC_PAD, true)
	set_process(false)
	set_process_input(false)


func is_driving() -> bool:
	return state == State.DRIVING


## Waits for the click that places the car.
func begin() -> void:
	if state == State.OFF:
		state = State.PLACING
		set_process_input(true)
		Input.set_default_cursor_shape(Input.CURSOR_CROSS)


## Ends placing or driving; the camera goes back to its earlier height over where the car is.
func stop() -> void:
	if state == State.OFF:
		return
	var was_driving := state == State.DRIVING
	state = State.OFF
	set_process(false)
	set_process_input(false)
	Input.set_default_cursor_shape(Input.CURSOR_ARROW)
	if not was_driving:
		return
	for node in _hidden:
		if is_instance_valid(node):
			node.visible = true
	_hidden.clear()
	_car.visible = false
	_light.visible = false
	_hud.visible = false
	_menu.visible = false
	input_manager._configure_world_camera_policy()
	var camera := _camera()
	if camera != null and _view_before.size() == 7:
		camera.set_view_state(PackedFloat32Array([car_position.x, car_position.y, car_position.z,
			_camera_yaw, _view_before[4], _view_before[5], _view_before[6]]))


func _input(event: InputEvent) -> void:
	if state == State.PLACING:
		_placing_input(event)
	elif state == State.DRIVING:
		_driving_input(event)


func _placing_input(event: InputEvent) -> void:
	if event is InputEventKey and event.pressed and event.keycode == KEY_ESCAPE:
		stop()
		get_viewport().set_input_as_handled()
	elif event is InputEventMouseButton and event.pressed \
			and get_viewport().gui_get_hovered_control() == null:
		if event.button_index == MOUSE_BUTTON_RIGHT:
			stop()
			get_viewport().set_input_as_handled()
		elif event.button_index == MOUSE_BUTTON_LEFT and not event.alt_pressed:
			get_viewport().set_input_as_handled()
			_place(event.position)


func _driving_input(event: InputEvent) -> void:
	if event is InputEventKey and not event.pressed:
		return
	if event is InputEventKey and (event.meta_pressed or event.keycode in [KEY_COMMA, KEY_PERIOD]):
		return
	if _menu.visible and _menu_input(event):
		get_viewport().set_input_as_handled()
		return
	if event is InputEventKey:
		if not event.echo:
			match event.keycode:
				KEY_ESCAPE: stop()
				KEY_C: _menu.visible = true
				KEY_Q: _indicate(INDICATOR_LEFT)
				KEY_E: _indicate(INDICATOR_RIGHT)
	elif event is InputEventJoypadButton:
		if event.button_index == JOY_BUTTON_RIGHT_STICK:
			_look_back = event.pressed
		elif event.pressed:
			match event.button_index:
				JOY_BUTTON_Y: _menu.visible = true
				JOY_BUTTON_START: stop()
				JOY_BUTTON_DPAD_LEFT: _indicate(INDICATOR_LEFT)
				JOY_BUTTON_DPAD_RIGHT: _indicate(INDICATOR_RIGHT)
				JOY_BUTTON_DPAD_UP: _zoom(2.0)
				JOY_BUTTON_DPAD_DOWN: _zoom(-2.0)
	elif event is InputEventMouseButton:
		if event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_UP:
			_zoom(1.0)
		elif event.pressed and event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
			_zoom(-1.0)
		elif _menu.visible and _menu.get_global_rect().has_point(event.position):
			return
	elif event is InputEventMouseMotion:
		if event.button_mask & MOUSE_BUTTON_MASK_MIDDLE:
			_look_by(-event.relative.x * 0.004, -event.relative.y * 0.003)
		elif _menu.visible:
			return
	elif event is InputEventPanGesture:
		_zoom(-event.delta.y)
	elif event is InputEventMagnifyGesture:
		_zoom(log(event.factor) / log(1.2))
	get_viewport().set_input_as_handled()


# The open menu's own keys and buttons; whether `event` was one.
func _menu_input(event: InputEvent) -> bool:
	if event is InputEventJoypadMotion:
		if event.axis != JOY_AXIS_LEFT_X and event.axis != JOY_AXIS_LEFT_Y:
			return false
		# One step a push: the stick must come back before it steps again.
		var x := Input.get_joy_axis(event.device, JOY_AXIS_LEFT_X)
		var y := Input.get_joy_axis(event.device, JOY_AXIS_LEFT_Y)
		if maxf(absf(x), absf(y)) < 0.35:
			_stick_held = false
		elif not _stick_held and maxf(absf(x), absf(y)) > 0.6:
			_stick_held = true
			_menu_step(Vector2i(int(signf(x)), 0) if absf(x) > absf(y) else Vector2i(0, int(signf(y))))
		return true
	if event is InputEventKey:
		match event.keycode:
			KEY_UP, KEY_W: _menu_step(Vector2i.UP)
			KEY_DOWN, KEY_S: _menu_step(Vector2i.DOWN)
			KEY_LEFT, KEY_A: _menu_step(Vector2i.LEFT)
			KEY_RIGHT, KEY_D: _menu_step(Vector2i.RIGHT)
			KEY_C, KEY_ESCAPE, KEY_ENTER, KEY_KP_ENTER: _menu.visible = event.echo
			_: return false
		return true
	if event is InputEventJoypadButton and event.pressed:
		match event.button_index:
			JOY_BUTTON_DPAD_UP: _menu_step(Vector2i.UP)
			JOY_BUTTON_DPAD_DOWN: _menu_step(Vector2i.DOWN)
			JOY_BUTTON_DPAD_LEFT: _menu_step(Vector2i.LEFT)
			JOY_BUTTON_DPAD_RIGHT: _menu_step(Vector2i.RIGHT)
			JOY_BUTTON_A, JOY_BUTTON_B, JOY_BUTTON_Y:
				_menu.visible = false
				# The closing press must not also be the accelerator.
				_wait_for_release = event.button_index == JOY_BUTTON_A
			_: return false
		return true
	return false


func _menu_step(step: Vector2i) -> void:
	if step.y != 0:
		_menu.move(step.y)
	else:
		_menu.recolour(step.x)


# Turns an indicator on, or off when it is on already.
func _indicate(side: int) -> void:
	_indicators = 0 if _indicators == side else side


func _look_by(yaw: float, pitch: float) -> void:
	_look_yaw = wrapf(_look_yaw + yaw, -PI, PI)
	_look_pitch = clampf(_look_pitch + pitch, -0.9, 0.1)


func _zoom(notches: float) -> void:
	_distance = clampf(_distance / pow(1.15, notches), NEAR_M, FAR_M)


# Puts the car where the view's ray meets a road, in its right-hand lane, facing away from the view.
func _place(mouse: Vector2) -> void:
	var camera := _camera()
	if camera == null:
		return
	var hit = simulation_node.intersect_world_surface(camera.project_ray_origin(mouse),
		camera.project_ray_normal(mouse), true)
	var edge: int = simulation_node.get_hovered_edge(hit.x, hit.z) if hit != null else -1
	if edge < 0:
		if input_manager.undo_notice:
			input_manager.undo_notice.show_line("Click a road to drive from")
		return
	var ahead := -camera.global_basis.z
	start_on_edge(edge, hit, Vector2(ahead.x, ahead.z))


## Starts the drive on road `edge` beside `near`, facing the way along it nearest to `towards`.
func start_on_edge(edge: int, near: Vector3, towards: Vector2) -> void:
	var line: PackedVector3Array = simulation_node.get_edge_geometry_3d(edge)
	var at := near
	var along := towards.normalized()
	var best := INF
	for i in line.size() - 1:
		var on := Geometry3D.get_closest_point_to_segment(near, line[i], line[i + 1])
		var d := Vector2(on.x - near.x, on.z - near.z).length_squared()
		var step := Vector2(line[i + 1].x - line[i].x, line[i + 1].z - line[i].z)
		if d < best and step.length_squared() > 0.0001:
			best = d
			at = on
			along = step.normalized()
	if along.dot(towards) < 0.0:
		along = -along
	var right := Vector2(-along.y, along.x) * minf(float(simulation_node.get_edge_width(edge)) * 0.25, 1.75)
	start(at + Vector3(right.x, 0.0, right.y), atan2(-along.x, -along.y))


## Starts the drive at `at`, facing `yaw` (0 is -Z, left turns positive).
func start(at: Vector3, yaw: float) -> void:
	var camera := _camera()
	if camera == null:
		return
	input_manager._cancel_active_tool()
	if input_manager.building_inspector:
		input_manager.building_inspector.close_window()
	if input_manager.agent_inspector:
		input_manager.agent_inspector.end_inspection()
	Input.set_default_cursor_shape(Input.CURSOR_ARROW)
	_build()
	_view_before = camera.get_view_state()
	speed = 0.0
	steer = 0.0
	heading = yaw
	travel = yaw
	yaw_rate = 0.0
	slide = 0.0
	_drifting = false
	_sway = 0.0
	_marks.lift()
	_fall = 0.0
	_look_yaw = 0.0
	_look_pitch = 0.0
	_look_back = false
	_stick_look = false
	_wait_for_release = false
	_indicators = 0
	_pitch = 0.0
	_lean = 0.0
	car_position = at
	car_position.y = _ground(Vector2(at.x, at.z), at.y + 0.5)
	_obstacles.begin(simulation_node, get_tree(), Vector2(at.x, at.z))
	_camera_yaw = yaw
	_camera_y = car_position.y
	state = State.DRIVING
	camera.cancel_motion()
	camera.set_distance_bounds(NEAR_M, input_manager.WORLD_CAMERA_MAX_DISTANCE_M)
	for path in ["../MainUI", "../TopMenu"]:
		var node := input_manager.get_node_or_null(path)
		if node != null and node.visible:
			node.visible = false
			_hidden.append(node)
	_car.visible = true
	_hud.visible = true
	set_process_input(true)
	set_process(true)
	advance(0.0, 0.0, 0.0)


func _process(delta: float) -> void:
	if not input_manager.is_world_ready():
		stop()
		return
	var pedal := 0.0
	var turn := 0.0
	var handbrake := false
	if get_window().has_focus():
		var pads := Input.get_connected_joypads()
		# The menu takes the pedals and the stick; the car rolls on meanwhile.
		if not _menu.visible:
			pedal = _pedal(pads)
			turn = _turn(pads)
			handbrake = _handbrake_held(pads)
		_look_with_stick(pads, delta)
	advance(minf(delta, 0.1), pedal, turn, handbrake)


# The right stick turns the view round the car and lets it swing back when released.
func _look_with_stick(pads: Array[int], delta: float) -> void:
	var stick := Vector2.ZERO
	for pad in pads:
		stick.x += _past_deadzone(Input.get_joy_axis(pad, JOY_AXIS_RIGHT_X))
		stick.y += _past_deadzone(Input.get_joy_axis(pad, JOY_AXIS_RIGHT_Y))
	if stick != Vector2.ZERO:
		_stick_look = true
		_look_by(-stick.x * 2.6 * delta, -stick.y * 1.4 * delta)
	elif _stick_look:
		var back := exp(-4.0 * delta)
		_look_yaw *= back
		_look_pitch *= back
		_stick_look = absf(_look_yaw) + absf(_look_pitch) > 0.01


# An axis from its dead zone's edge (0) to its end (1), signed.
static func _past_deadzone(value: float) -> float:
	return signf(value) * maxf(absf(value) - STICK_DEADZONE, 0.0) / (1.0 - STICK_DEADZONE)


# 1 accelerates, -1 brakes; a trigger gives any amount between.
func _pedal(pads: Array[int]) -> float:
	var forward := Input.is_physical_key_pressed(KEY_W) or Input.is_key_pressed(KEY_UP)
	var back := Input.is_physical_key_pressed(KEY_S) or Input.is_key_pressed(KEY_DOWN)
	var gas := 1.0 if forward else 0.0
	var brake := 1.0 if back else 0.0
	var held := false
	for pad in pads:
		held = held or Input.is_joy_button_pressed(pad, JOY_BUTTON_A)
		if Input.is_joy_button_pressed(pad, JOY_BUTTON_X):
			brake = 1.0
		gas = maxf(gas, _past_deadzone(Input.get_joy_axis(pad, JOY_AXIS_TRIGGER_RIGHT)))
		brake = maxf(brake, _past_deadzone(Input.get_joy_axis(pad, JOY_AXIS_TRIGGER_LEFT)))
	_wait_for_release = _wait_for_release and held
	if held and not _wait_for_release:
		gas = 1.0
	return -brake if brake > 0.0 else gas


func _handbrake_held(pads: Array[int]) -> bool:
	return Input.is_physical_key_pressed(KEY_SPACE) \
		or pads.any(func(pad: int) -> bool: return Input.is_joy_button_pressed(pad, JOY_BUTTON_RIGHT_SHOULDER))


# 1 is full left.
func _turn(pads: Array[int]) -> float:
	var turn := 0.0
	if Input.is_physical_key_pressed(KEY_A) or Input.is_key_pressed(KEY_LEFT):
		turn += 1.0
	if Input.is_physical_key_pressed(KEY_D) or Input.is_key_pressed(KEY_RIGHT):
		turn -= 1.0
	for pad in pads:
		# Finer near the middle, full lock at the end.
		var x := _past_deadzone(Input.get_joy_axis(pad, JOY_AXIS_LEFT_X))
		turn -= signf(x) * pow(absf(x), 1.5)
	return clampf(turn, -1.0, 1.0)


## One step of the drive: `pedal` 1 accelerates and -1 brakes, `turn` 1 is full left. O(1): five
## ground heights for the car, one for the camera.
func advance(delta: float, pedal: float, turn: float, handbrake := false) -> void:
	_handbrake = handbrake
	var from := travel
	# In small steps, so the car handles the same at any frame rate.
	var steps := maxi(ceili(delta / DYNAMICS_STEP), 1)
	var moved := Vector2.ZERO
	for i in steps:
		_advance_speed(delta / steps, pedal)
		_advance_turn(delta / steps, pedal, turn)
		moved += Vector2(-sin(travel), -cos(travel)) * speed * delta / steps
	# The front wheels follow the stick, and in a drift the way the car really goes.
	var slip := slip_angle()
	var wheels := lerpf(turn * MAX_STEER * clampf(1.6 - absf(speed) / 30.0, 0.3, 1.0), turn * 0.2 - slip, slide)
	steer = move_toward(steer, clampf(wheels, -MAX_STEER, MAX_STEER), STEER_RATE * delta)
	_roll = wrapf(_roll + (0.0 if handbrake else speed * delta / _wheel_radius), 0.0, TAU)
	# The body leans out of the bend.
	var pull := 0.0 if delta <= 0.0 else angle_difference(from, travel) / delta * speed
	_sway = lerpf(_sway, clampf(pull / _grip, -1.0, 1.0) * 0.06, 1.0 - exp(-8.0 * delta))
	# In short moves, so a fast car does not pass through a wall between two frames.
	moved *= cos(_pitch)
	var moves := maxi(ceili(moved.length() / MOVE_M), 1)
	for i in moves:
		_move(moved / moves)
		if _collide(delta / moves):
			break
	_settle(delta, Vector2(-sin(heading), -cos(heading)))
	_draw_car()
	_mark_road()
	_follow(delta)
	_speed_label.text = "%d km/h" % roundi(absf(speed) * 3.6)


## The angle from where the car moves to where it points; positive with the nose to the left.
func slip_angle() -> float:
	return angle_difference(travel, heading)


func _advance_turn(delta: float, pedal: float, turn: float) -> void:
	var slip := slip_angle()
	var pace := absf(speed)
	if _handbrake and speed > DRIFT_MIN_SPEED and absf(turn) > 0.2:
		_drifting = true
	elif speed < DRIFT_MIN_SPEED * 0.7 or (not _handbrake
			and (pedal <= 0.0 or (absf(slip) < 0.1 and absf(turn) < 0.3))):
		_drifting = false
	slide = move_toward(slide, 1.0 if _drifting else 0.0, (SLIDE_RATE if _drifting else BITE_RATE) * delta)
	# With grip: the bend the stick asks for, as tight as the tyres hold at this speed.
	var grip_yaw := turn * signf(speed) * minf(minf(pace / _turn_radius, MAX_TURN_RATE), _grip * (1.0 if pedal > 0.0 else LIFT_BITE) / maxf(pace, 0.1))
	var grip_travel := GRIP_RATE * slip
	# Sliding: the stick sets the slip, and the travel bends towards where the nose points.
	var wanted := turn * (HANDBRAKE_SLIP if _handbrake else DRIFT_SLIP) + signf(slip) * DRIFT_HOLD * minf(absf(slip) / 0.1, 1.0)
	var slide_travel := _slide_grip * clampf(slip / 0.6, -1.0, 1.0) / maxf(pace, DRIFT_MIN_SPEED)
	var slide_yaw := slide_travel + DRIFT_RATE * (wanted - slip)
	yaw_rate = lerpf(yaw_rate, lerpf(grip_yaw, slide_yaw, slide), 1.0 - exp(-YAW_RESPONSE * delta))
	heading = wrapf(heading + yaw_rate * delta, -PI, PI)
	# Squared, so the tyres bite gently out of a drift.
	var hold := (1.0 - slide) * (1.0 - slide)
	travel = wrapf(travel + lerpf(slide_travel, grip_travel, hold) * delta, -PI, PI)


func _advance_speed(delta: float, pedal: float) -> void:
	_braking = pedal < 0.0 and speed > 0.1
	if pedal > 0.0 and not (_handbrake and not _drifting):
		if speed < 0.0:
			_braking = true
			speed = minf(speed + _brake_rate * delta, 0.0)
		else:
			speed += _acceleration * maxf(1.0 - speed / _top_speed, -0.3) * pedal * delta
	elif pedal < 0.0:
		if speed > 0.0:
			speed = maxf(speed + pedal * _brake_rate * delta, 0.0)
		else:
			speed = maxf(speed - _acceleration * 0.6 * delta, -REVERSE_SPEED_MPS)
	else:
		speed = move_toward(speed, 0.0, (ROLLING_DRAG + absf(speed) * 0.03) * delta)
	if _handbrake:
		speed = move_toward(speed, 0.0, HANDBRAKE_BRAKING * delta)
	# Hard bends and tyres dragged sideways cost speed.
	speed -= speed * BEND_DRAG * minf(absf(yaw_rate) / MAX_TURN_RATE, 1.0) * delta
	speed -= speed * DRIFT_DRAG * absf(sin(slip_angle())) * delta


# The rear tyres mark the ground while they slide sideways or the handbrake locks them.
func _mark_road() -> void:
	var strength := 0.0
	if _fall <= 0.0 and absf(speed) > 2.0:
		strength = smoothstep(MARK_SLIP, 0.45, absf(slip_angle())) * slide
		if _handbrake:
			strength = maxf(strength, 0.6)
	for wheel in 2:
		var at := _car.global_transform * Vector3((wheel - 0.5) * _track, 0.0, _rear_axle)
		if strength > 0.0:
			at.y = _ground(Vector2(at.x, at.z), car_position.y)
		_marks.lay(wheel, at, MARK_WIDTH_M, strength * 0.8)


# Moves the car over the ground; deep water and the world's edge stop it.
func _move(step: Vector2) -> void:
	var next := Vector2(car_position.x, car_position.z) + step
	var half: Vector2 = simulation_node.get_terrain_world_size() * 0.5 - Vector2(5.0, 5.0)
	var water: float = simulation_node.get_camera_water_surface_at(next)
	var wet := is_finite(water) and water - _ground(next, car_position.y) > DEEP_WATER_M \
		and water > car_position.y
	# Only outward: a road that enters the map starts on its edge.
	var out := (absf(next.x) > half.x and next.x * step.x > 0.0) \
		or (absf(next.y) > half.y and next.y * step.y > 0.0)
	if wet or out:
		speed = 0.0
		return
	car_position.x = next.x
	car_position.z = next.y


# Pushes the car out of what it hits: a circle at its nose, middle and tail. The speed into the
# wall bounces back a little, the rest scrapes along it and turns the car with it. True when
# something solid changed the way it moves.
func _collide(delta: float) -> bool:
	var struck := false
	var velocity := Vector2(-sin(travel), -cos(travel)) * speed
	_obstacles.follow(Vector2(car_position.x, car_position.z), velocity)
	var ahead := Vector2(-sin(heading), -cos(heading))
	var radius := _size.y * 0.5
	var reach := maxf(_size.x * 0.5 - radius, 0.0)
	var circles := maxi(ceili(reach / radius), 1)
	for i in range(-circles, circles + 1):
		var at := Vector2(car_position.x, car_position.z) + ahead * reach * i / circles
		var contact := _obstacles.hit(at, radius, car_position.y)
		if contact.is_empty():
			continue
		if not contact.shape.sign_at.is_empty():
			_obstacles.knock_over(contact.shape, velocity if absf(speed) > 0.5 else -contact.normal)
			speed *= 1.0 - SIGN_SPEED_LOSS
			velocity *= 1.0 - SIGN_SPEED_LOSS
			continue
		var normal: Vector2 = contact.normal
		car_position.x += normal.x * contact.depth
		car_position.z += normal.y * contact.depth
		var into := velocity.dot(normal)
		if into >= 0.0:
			continue
		struck = true
		velocity -= normal * into * (1.0 + BOUNCE)
		velocity *= exp(-SCRAPE_DRAG * delta)
		speed = velocity.length()
		if speed < 0.1:
			speed = 0.0
			travel = heading
		elif velocity.dot(ahead) >= 0.0:
			travel = atan2(-velocity.x, -velocity.y)
			heading = lerp_angle(heading, travel, 1.0 - exp(-SCRAPE_TURN_RATE * delta))
		else:
			# Thrown back: the car rolls backwards.
			speed = -minf(speed, REVERSE_SPEED_MPS)
			travel = atan2(velocity.x, velocity.y)
	return struck


# Sets the car's height, pitch and lean from the ground under its wheels.
func _settle(delta: float, ahead: Vector2) -> void:
	var right := Vector2(-ahead.y, ahead.x)
	var at := Vector2(car_position.x, car_position.z)
	var front := ahead * _front_axle
	var rear := ahead * _rear_axle
	var side := right * _track * 0.5
	var fl := _ground(at + front - side, car_position.y)
	var fr := _ground(at + front + side, car_position.y)
	var bl := _ground(at - rear - side, car_position.y)
	var br := _ground(at - rear + side, car_position.y)
	var weight := 1.0 if delta <= 0.0 else 1.0 - exp(-SETTLE_RATE * delta)
	var ground := lerpf((bl + br) * 0.5, (fl + fr) * 0.5, _rear_axle / _wheel_base)
	# On the slope the height moves with the car, so only the change of slope is smoothed.
	var y := car_position.y + speed * sin(_pitch) * delta
	if ground < y - 0.35:
		_fall += GRAVITY * delta
		y = maxf(y - _fall * delta, ground)
	else:
		_fall = 0.0
		y = lerpf(y, ground, weight)
		_pitch = lerpf(_pitch, atan2((fl + fr - bl - br) * 0.5, _wheel_base), weight)
		_lean = lerpf(_lean, atan2((fl + bl - fr - br) * 0.5, _track), weight)
	car_position.y = y


# The surface the car can stand on at `at`: the top one, or, where that is over the car (a deck
# above, a tunnel's hill), the first one below its roof. Its own height when none answers.
func _ground(at: Vector2, from_y: float) -> float:
	var top: float = simulation_node.get_world_surface_height(at)
	if top <= from_y + STEP_UP_M:
		return top
	var hit = simulation_node.hover_world_surface(Vector3(at.x, from_y + STEP_UP_M, at.y), Vector3.DOWN)
	return hit.y if hit is Vector3 else from_y


func _draw_car() -> void:
	var frame := Basis(Vector3.UP, heading) * Basis(Vector3.RIGHT, _pitch) * Basis(Vector3.BACK, -_lean - _sway)
	_car.global_transform = Transform3D(frame, car_position)
	var lamps := LIGHTS_ON | _indicators
	if _braking:
		lamps |= BRAKE
	if speed < -0.1:
		lamps |= REVERSE
	_car.multimesh.set_instance_custom_data(0, Color(steer, _roll, float(lamps), float(_paint)))
	var night := smoothstep(VehicleHeadlights.LAMPS_ON_ELEVATION_DEG.x,
		VehicleHeadlights.LAMPS_ON_ELEVATION_DEG.y, SceneLighting.current_sun_elevation_deg)
	_light.visible = night > 0.0
	_light.light_energy = VehicleHeadlights.CONE_ENERGY * night


func _follow(delta: float) -> void:
	var camera := _camera()
	if camera == null:
		return
	var turn := 1.0 if delta <= 0.0 else 1.0 - exp(-CAMERA_TURN_RATE * delta)
	# In a drift it looks where the car goes, so the car is seen from its side.
	_camera_yaw = lerp_angle(_camera_yaw, travel + slip_angle() * 0.3, turn)
	var rise := 1.0 if delta <= 0.0 else 1.0 - exp(-CAMERA_HEIGHT_RATE * delta)
	_camera_y = lerpf(_camera_y + speed * sin(_pitch) * delta, car_position.y, rise)
	var yaw := _camera_yaw + _look_yaw + (PI if _look_back else 0.0)
	var pitch := clampf(CAMERA_PITCH + _look_pitch, -1.4, -0.1)
	var pivot := Vector3(car_position.x, _camera_y + _size.z * AIM_HEIGHT, car_position.z)
	# Pitched up over ground that would cover the eye.
	var reach := _distance * cos(pitch)
	var eye := Vector2(pivot.x + sin(yaw) * reach, pivot.z + cos(yaw) * reach)
	var need := _ground(eye, pivot.y) + CAMERA_CLEARANCE_M - pivot.y
	pitch = minf(pitch, -asin(clampf(need / _distance, 0.0, 0.95)))
	camera.terrain_clearance_enabled = false
	camera.set_view_state(PackedFloat32Array([pivot.x, pivot.y, pivot.z, yaw, pitch, _distance, 0.0]))


func _camera() -> CameraNode:
	return get_viewport().get_camera_3d() as CameraNode


# The car, its headlight and the speed readout: the traffic's own model and materials, one car.
func _build() -> void:
	if _car == null:
		_car = MultiMeshInstance3D.new()
		_car.name = "DrivenCar"
		add_child(_car)
		_marks = TyreMarks.new()
		add_child(_marks)
		_light = SpotLight3D.new()
		_light.shadow_enabled = false
		_light.light_volumetric_fog_energy = 0.0
		_light.light_color = VehicleHeadlights.COLOR
		_light.light_specular = 0.3
		_light.spot_range = VehicleHeadlights.RANGE_M
		_light.spot_attenuation = VehicleHeadlights.DECAY
		_light.spot_angle = VehicleHeadlights.CONE_ANGLE_DEG
		_light.spot_angle_attenuation = VehicleHeadlights.CONE_ANGLE_ATTENUATION
		_car.add_child(_light)
		_build_hud()
	# The packs can change between drives.
	_resources.refresh(simulation_node)
	if _look >= _resources.looks.size():
		_look = 0
		_paint = 0
	_menu.fill(_resources.looks, _look, _paint)
	_show_car(_look, _paint)


# Draws look `look` in paint `paint` and drives like it.
func _show_car(look: int, paint: int) -> void:
	var same := look == _look and _car.multimesh != null and _built_revision == _resources.revision
	_look = look
	_paint = paint
	if same:
		return
	_built_revision = _resources.revision
	var mesh := _resources.mesh_for_bucket(look * VehicleResources.TIERS)
	var multimesh := MultiMesh.new()
	multimesh.transform_format = MultiMesh.TRANSFORM_3D
	multimesh.use_custom_data = true
	multimesh.mesh = mesh
	multimesh.instance_count = 1
	multimesh.set_instance_transform(0, Transform3D.IDENTITY)
	_car.multimesh = multimesh
	if mesh.has_meta(VehicleLamps.HEAD_LAMP_META):
		var lamp: Vector3 = mesh.get_meta(VehicleLamps.HEAD_LAMP_META)
		_light.position = Vector3(0.0, lamp.y, lamp.z - 0.15)
	if look < _resources.looks.size():
		_measure(_resources.looks[look])
	_distance = clampf(_size.x * CAMERA_LENGTHS, NEAR_M, FAR_M)


# The vehicle's size, axles, track and wheel radius (a wheel stands on the ground), and how it
# drives by its length.
func _measure(entry: Dictionary) -> void:
	_size = entry["size"]
	var truck := _size.x > CAR_LENGTH_M
	_top_speed = TRUCK_TOP_SPEED_MPS if truck else CAR_TOP_SPEED_MPS
	_acceleration = TRUCK_ACCELERATION if truck else CAR_ACCELERATION
	_brake_rate = TRUCK_BRAKING if truck else CAR_BRAKING
	_grip = TRUCK_GRIP if truck else CAR_GRIP
	_slide_grip = TRUCK_SLIDE_GRIP if truck else CAR_SLIDE_GRIP
	_turn_radius = TRUCK_TURN_RADIUS if truck else CAR_TURN_RADIUS
	var wheels: PackedVector4Array = entry["wheels"]
	if wheels.size() < 4:
		return
	var low := Vector3(INF, INF, INF)
	var high := -low
	for wheel in wheels:
		var centre := Vector3(wheel.x, wheel.y, wheel.z)
		low = low.min(centre)
		high = high.max(centre)
	_front_axle = maxf(-low.z, 0.5)
	_rear_axle = maxf(high.z, 0.5)
	_wheel_base = _front_axle + _rear_axle
	_track = maxf(high.x - low.x, 0.5)
	_wheel_radius = maxf(low.y, 0.1)


func _build_hud() -> void:
	_hud = CanvasLayer.new()
	add_child(_hud)
	_speed_label = Label.new()
	_speed_label.add_theme_font_size_override("font_size", 28)
	_speed_label.add_theme_color_override("font_color", UIStyle.TEXT_PRIMARY)
	_speed_label.add_theme_color_override("font_shadow_color", Color(0.0, 0.0, 0.0, 0.7))
	_speed_label.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
	_speed_label.mouse_filter = Control.MOUSE_FILTER_IGNORE
	_hud.add_child(_speed_label)
	_speed_label.set_anchors_and_offsets_preset(Control.PRESET_BOTTOM_RIGHT, Control.PRESET_MODE_MINSIZE, 28)
	_speed_label.grow_horizontal = Control.GROW_DIRECTION_BEGIN
	_speed_label.grow_vertical = Control.GROW_DIRECTION_BEGIN
	_menu = CarMenu.new()
	_menu.visible = false
	_menu.chosen.connect(_show_car)
	_hud.add_child(_menu)
	_menu.position = Vector2(28.0, 28.0)
