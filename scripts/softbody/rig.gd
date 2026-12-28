class_name SoftBodyRig
extends Node3D

var _sim: SoftBodySim
var _view := SoftBodyView.new()


func _ready() -> void:
	add_child(_view)


func _physics_process(delta: float) -> void:
	if _sim:
		_sim.advance(delta)


func simulate(sim: SoftBodySim) -> void:
	_sim = sim
	_view.sim = sim
