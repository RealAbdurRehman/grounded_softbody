extends SoftBodyRig

@export var nodes := Vector3i(4, 4, 4)
@export var mass_kg: float = 4.0

@export var spring: float = 600000.0

@export var damp: float = 150.0
@export var damp_cutoff_hz: float = 0.0

@export var deform: float = 800.0
@export var strength: float = 2500.0
@export var plastic: float = 0.98

@export var ground: GroundType = preload("res://assets/grounds/concrete.tres")
@export var node_grip: float = 0.5

@export var length_m: float = 1.0
@export var height_m: float = 3.0

@export var tilt_deg: float = 20.0
@export var speed := Vector3.ZERO

@export var self_collision: bool = true


func _ready() -> void:
	super()
	_drop()


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("reset"):
		_drop()


func _drop() -> void:
	var spacing: float = length_m / maxi(nodes[nodes.max_axis_index()] - 1, 1)
	var centre: Vector3 = global_position + Vector3.UP * height_m

	var sim := SoftBodySim.new()
	var cells: Array[Vector3i] = []

	for x in nodes.x:
		for y in nodes.y:
			for z in nodes.z:
				var cell := Vector3i(x, y, z)
				var offset: Vector3 = Vector3(cell * 2 - (nodes - Vector3i.ONE)) * 0.5 * spacing

				var at: Vector3 = centre + offset.rotated(Vector3.BACK, deg_to_rad(tilt_deg))
				var node: int = sim.add_node(at, mass_kg)
				sim.set_node_grip(node, node_grip)
				sim.set_node_velocity(node, speed)

				cells.append(cell)

	for a in cells.size():
		for b in range(a + 1, cells.size()):
			if (cells[a] - cells[b]).length_squared() <= 3:
				var beam: int = sim.add_beam(a, b, spring, damp)
				sim.set_beam_limits(beam, deform, strength, plastic)
				sim.set_beam_damp_cutoff(beam, damp_cutoff_hz)

	if self_collision:
		_add_skin(sim)

	sim.set_floor(global_position.y + SoftBodyView.NODE_RADIUS, GroundType.values(ground))

	simulate(sim)


func _add_skin(sim: SoftBodySim) -> void:
	for axis: int in 3:
		var u: int = (axis + 1) % 3
		var v: int = (axis + 2) % 3

		for side: int in [0, nodes[axis] - 1]:
			for i: int in nodes[u] - 1:
				for j: int in nodes[v] - 1:
					var cell := Vector3i.ZERO
					cell[axis] = side

					cell[u] = i
					cell[v] = j

					var step_u := Vector3i.ZERO
					var step_v := Vector3i.ZERO
					step_u[u] = 1
					step_v[v] = 1

					var corner: int = _node_at(cell)
					var opposite: int = _node_at(cell + step_u + step_v)

					var along_u: int = _node_at(cell + step_u)
					var along_v: int = _node_at(cell + step_v)

					if side == 0:
						sim.add_triangle(corner, opposite, along_u)
						sim.add_triangle(corner, along_v, opposite)
					else:
						sim.add_triangle(corner, along_u, opposite)
						sim.add_triangle(corner, opposite, along_v)


func _node_at(cell: Vector3i) -> int:
	return (cell.x * nodes.y + cell.y) * nodes.z + cell.z
