extends Node3D

@export var mass_kg: float = 25.0

@export var spring: float = 4300000.0
@export var damp: float = 580.0

@export var friction: float = 0.8

@export var length_m: float = 1.0
@export var height_m: float = 2.0

@export var tilt_deg: float = 70.0

var _sim: SoftBodySim
var _view := SoftBodyView.new()


func _ready() -> void:
	add_child(_view)
	_drop()


func _physics_process(delta: float) -> void:
	_sim.advance(delta)


func _unhandled_input(event: InputEvent) -> void:
	if not event is InputEventKey or not event.pressed or event.echo:
		return

	if event.physical_keycode == KEY_R:
		_drop()


func _drop() -> void:
	var half: Vector3 = Vector3.RIGHT.rotated(Vector3.BACK, deg_to_rad(tilt_deg)) * length_m * 0.5
	var centre: Vector3 = global_position + Vector3.UP * height_m

	_sim = SoftBodySim.new()
	_sim.add_node(centre - half, mass_kg)
	_sim.add_node(centre + half, mass_kg)
	_sim.add_beam(0, 1, spring, damp)

	_sim.set_floor(global_position.y + SoftBodyView.NODE_RADIUS, friction)

	_view.sim = _sim
