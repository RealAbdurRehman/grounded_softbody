class_name SoftBodyRig
extends Node3D

@export var show_broken: bool = false

var _sim: SoftBodySim

var _view := SoftBodyView.new()
var _grab := SoftBodyGrab.new()
var _bodies := SoftBodyBodies.new()


func _ready() -> void:
	_view.show_broken = show_broken

	add_child(_view)
	add_child(_grab)


func _physics_process(delta: float) -> void:
	if _sim:
		_bodies.gather(_sim, get_world_3d().direct_space_state, delta)
		_sim.advance(delta)
		_bodies.push(_sim)


func simulate(sim: SoftBodySim) -> void:
	_add_colliders(sim)

	_sim = sim

	_view.sim = sim
	_grab.sim = sim


func _add_colliders(sim: SoftBodySim) -> void:
	sim.set_node_radius(SoftBodyView.NODE_RADIUS)

	for node: Node in get_tree().root.find_children("*", "CollisionShape3D", true, false):
		var collision: CollisionShape3D = node
		var body: Node = collision.get_parent() as StaticBody3D

		if (body and body is not AnimatableBody3D and not collision.disabled):
			var grip := GroundType.values(body.physics_material_override)
			var ground := body.physics_material_override as GroundType

			if ground and ground.is_soft():
				sim.add_soft_ground(
					collision.shape,
					collision.global_transform,
					grip,
					ground.fluid(),
					ground.bed(),
				)
			else:
				sim.add_collider(collision.shape, collision.global_transform, grip)
