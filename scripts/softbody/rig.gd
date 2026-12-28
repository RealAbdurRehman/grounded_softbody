class_name SoftBodyRig
extends Node3D

@export var show_broken: bool = false

var _sim: SoftBodySim

var _view := SoftBodyView.new()
var _grab := SoftBodyGrab.new()


func _ready() -> void:
	_view.show_broken = show_broken

	add_child(_view)
	add_child(_grab)


func _physics_process(delta: float) -> void:
	if _sim:
		_sim.advance(delta)


func simulate(sim: SoftBodySim) -> void:
	_sim = sim

	_view.sim = sim
	_grab.sim = sim
