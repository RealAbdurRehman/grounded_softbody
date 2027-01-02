class_name SoftBodyRig
extends Node3D

static var _rigs: Array[SoftBodyRig] = []

static var _stepped: int = -1

@export var show_broken: bool = false

@export var thickness_m: float = 0.02
@export var air_drag: float = 1.0

var _sim: SoftBodySim

var _view := SoftBodyView.new()
var _grab := SoftBodyGrab.new()
var _bodies := SoftBodyBodies.new()


func _enter_tree() -> void:
	_rigs.append(self)


func _exit_tree() -> void:
	_rigs.erase(self)


func _ready() -> void:
	_view.show_broken = show_broken

	add_child(_view)
	add_child(_grab)


func _physics_process(delta: float) -> void:
	if _stepped == Engine.get_physics_frames():
		return

	_stepped = Engine.get_physics_frames()
	_step_all(delta)


func _process(_delta: float) -> void:
	SoftBodySim.start_step.call_deferred()


func simulate(sim: SoftBodySim) -> void:
	_add_colliders(sim)

	_sim = sim

	_view.sim = sim
	_grab.sim = sim


func _step_all(delta: float) -> void:
	var space: PhysicsDirectSpaceState3D = get_world_3d().direct_space_state

	var rigs: Array[SoftBodyRig] = []
	var sims: Array[SoftBodySim] = []

	for rig: SoftBodyRig in _rigs:
		if rig._sim and rig.can_process():
			rig._bodies.gather(rig._sim, space, delta)

			rigs.append(rig)
			sims.append(rig._sim)

	SoftBodySim.advance_together(sims, delta)

	for rig: SoftBodyRig in rigs:
		rig._bodies.push(rig._sim)


func _add_colliders(sim: SoftBodySim) -> void:
	sim.set_thickness(thickness_m)
	sim.set_air_drag(air_drag)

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
