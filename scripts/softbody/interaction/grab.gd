class_name SoftBodyGrab
extends Node3D

const PICK_RADIUS: float = 0.12

const WHEEL_STEP: float = 1.1

const MIN_DISTANCE: float = 0.3
const DRAG_DEPTH_SPEED: float = 0.004

const MAX_LEAD: float = 0.5
const MAX_DISTANCE: float = 30.0

static var _grabs: Array[SoftBodyGrab] = []

var sim: SoftBodySim:
	set(value):
		sim = value
		_node = -1

var _node: int = -1

var _distance: float = 0.0
var _offset := Vector3.ZERO

var _cursor := Vector2.ZERO
var _line := SoftBodyGrabLine.new()

var _rip: bool = false


func _enter_tree() -> void:
	_grabs.append(self)


func _exit_tree() -> void:
	_grabs.erase(self)


func _ready() -> void:
	process_physics_priority = -1
	add_child(_line)


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventPanGesture and _node >= 0:
		_scale_distance(pow(WHEEL_STEP, -event.delta.y))

	if not event is InputEventMouseButton:
		return

	if event.button_index == MOUSE_BUTTON_LEFT:
		if event.pressed:
			_start(event.position, event.alt_pressed)
		else:
			_stop()

	if _node < 0 or not event.pressed:
		return

	if event.button_index == MOUSE_BUTTON_WHEEL_UP:
		_scale_distance(WHEEL_STEP)
	elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
		_scale_distance(1.0 / WHEEL_STEP)


func _input(event: InputEvent) -> void:
	if not event is InputEventMouseMotion or Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		return

	if not event.shift_pressed:
		_cursor += event.relative
	elif _node >= 0:
		_scale_distance(exp(-event.relative.y * DRAG_DEPTH_SPEED))


func _physics_process(_delta: float) -> void:
	if _node < 0:
		return

	if not Input.is_mouse_button_pressed(MOUSE_BUTTON_LEFT):
		_stop()
		return

	sim.grab_node(_node, _target(), _rip)


func _process(_delta: float) -> void:
	if _node < 0:
		_line.visible = false
		return

	_line.span(sim.get_node_position(_node), _target())


func _start(at: Vector2, rip: bool) -> void:
	if sim == null:
		return

	var camera: Camera3D = get_viewport().get_camera_3d()

	var from: Vector3 = camera.project_ray_origin(at)
	var direction: Vector3 = camera.project_ray_normal(at)

	_node = sim.pick_node(from, direction, PICK_RADIUS)
	if _node < 0 or _is_behind_another(from, direction):
		_node = -1

		return

	_rip = rip
	_cursor = at

	var node: Vector3 = sim.get_node_position(_node)
	_distance = (node - from).dot(direction)
	_offset = node - (from + direction * _distance)

	sim.grab_node(_node, _target(), _rip)


func _is_behind_another(from: Vector3, direction: Vector3) -> bool:
	var depth: float = (sim.get_node_position(_node) - from).dot(direction)

	for other: SoftBodyGrab in _grabs:
		if other == self or other.sim == null:
			continue

		var node: int = other.sim.pick_node(from, direction, PICK_RADIUS)
		if node >= 0 and (other.sim.get_node_position(node) - from).dot(direction) < depth:
			return true

	return false


func _stop() -> void:
	if _node < 0:
		return

	sim.release_node()
	_node = -1


func _scale_distance(factor: float) -> void:
	var camera: Camera3D = get_viewport().get_camera_3d()
	var moved: Vector3 = sim.get_node_position(_node) - _offset - camera.project_ray_origin(_cursor)
	var reached: float = moved.dot(camera.project_ray_normal(_cursor))

	_distance = clampf(_distance * factor, reached - MAX_LEAD, reached + MAX_LEAD)
	_distance = clampf(_distance, MIN_DISTANCE, MAX_DISTANCE)


func _target() -> Vector3:
	var camera: Camera3D = get_viewport().get_camera_3d()
	var ray: Vector3 = camera.project_ray_normal(_cursor) * _distance

	return camera.project_ray_origin(_cursor) + ray + _offset
