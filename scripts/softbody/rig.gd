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
	_add_colliders(sim)

	_sim = sim

	_view.sim = sim
	_grab.sim = sim


func _add_colliders(sim: SoftBodySim) -> void:
	sim.set_node_radius(SoftBodyView.NODE_RADIUS)

	for node: Node in get_tree().root.find_children("*", "CollisionShape3D", true, false):
		var collision: CollisionShape3D = node
		if collision.get_parent() is StaticBody3D and not collision.disabled:
			sim.add_collider(collision.shape, collision.global_transform)
