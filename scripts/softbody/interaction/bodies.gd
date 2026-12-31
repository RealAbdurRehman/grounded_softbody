class_name SoftBodyBodies
extends RefCounted

const MARGIN: float = 0.5

const MAX_HITS: int = 4096
const MAX_CONTACTS: int = 16

var _area := BoxShape3D.new()
var _query := PhysicsShapeQueryParameters3D.new()

var _near: Array[PhysicsBody3D] = []
var _fixed: Array[RID] = []

var _asleep: bool = false


func _init() -> void:
	_query.shape = _area


func gather(sim: SoftBodySim, space: PhysicsDirectSpaceState3D, delta: float) -> void:
	var bounds: AABB = sim.get_bounds(delta).grow(MARGIN)

	_area.size = bounds.size
	_query.transform = Transform3D(Basis(), bounds.get_center())

	_near.clear()
	for hit: Dictionary in space.intersect_shape(_query, MAX_HITS):
		var body := hit.collider as PhysicsBody3D
		if body is StaticBody3D and body is not AnimatableBody3D:
			_fixed.append(hit.rid)

		if (body is RigidBody3D or body is AnimatableBody3D) and body not in _near:
			_near.append(body)
			_send(sim, body)

	_query.exclude = _fixed


func push(sim: SoftBodySim) -> void:
	var asleep: bool = sim.is_asleep()
	var lay_down: bool = asleep and not _asleep

	_asleep = asleep

	for body: PhysicsBody3D in _near:
		var rigid := body as RigidBody3D
		if rigid == null or rigid.freeze:
			continue

		if lay_down:
			rigid.sleeping = true

		var impulse: Vector3 = sim.get_body_impulse(body.get_instance_id())
		var twist: Vector3 = sim.get_body_twist(body.get_instance_id())

		if impulse != Vector3.ZERO or twist != Vector3.ZERO:
			rigid.apply_central_impulse(impulse)
			rigid.apply_torque_impulse(twist)


func _send(sim: SoftBodySim, body: PhysicsBody3D) -> void:
	var state := PhysicsServer3D.body_get_direct_state(body.get_rid())
	var rigid := body as RigidBody3D

	var movable: bool = rigid != null and not rigid.freeze

	var inv_mass: float = 0.0

	var inertia := Basis(Vector3.ZERO, Vector3.ZERO, Vector3.ZERO)
	var gravity := Vector3.ZERO

	if movable:
		if rigid.max_contacts_reported < MAX_CONTACTS:
			rigid.max_contacts_reported = MAX_CONTACTS

		inv_mass = state.inverse_mass

		inertia = state.inverse_inertia_tensor
		gravity = state.total_gravity

	var id: int = body.get_instance_id()
	var frame: Transform3D = state.transform.orthonormalized()

	var added: bool = sim.set_body(
		id,
		frame,
		state.center_of_mass,
		inv_mass,
		inertia,
		state.linear_velocity,
		state.angular_velocity,
		gravity,
		GroundType.values(body.get(&"physics_material_override")),
	)

	if added:
		_add_shapes(sim, body, frame, state.center_of_mass_local)

	if not movable:
		return

	for i: int in state.get_contact_count():
		sim.add_body_support(
			id,
			state.get_contact_local_position(i),
			state.get_contact_local_normal(i),
			state.get_contact_collider_velocity_at_position(i),
		)


func _add_shapes(
	sim: SoftBodySim,
	body: PhysicsBody3D,
	frame: Transform3D,
	centre: Vector3,
) -> void:
	var local: Transform3D = frame.affine_inverse() * body.global_transform
	local.origin -= centre

	for owner: int in body.get_shape_owners():
		if body.is_shape_owner_disabled(owner):
			continue

		for i: int in body.shape_owner_get_shape_count(owner):
			sim.add_body_shape(
				body.get_instance_id(),
				body.shape_owner_get_shape(owner, i),
				local * body.shape_owner_get_transform(owner),
			)
