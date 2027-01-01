extends SoftBodyRig

@export var nodes := Vector3i(4, 4, 4)
@export var mass_kg: float = 4.0

@export var spring: float = 600000.0

@export var damp: float = 150.0
@export var damp_cutoff_hz: float = 0.0

@export var deform: float = 1800.0
@export var strength: float = 50000.0
@export var plastic: float = 0.0

@export var node_grip: float = 0.5

@export var length_m: float = 1.0

@export var tilt_deg: float = 20.0
@export var speed := Vector3.ZERO

@export var self_collision: bool = true

@export var part_from: int = 0
@export var part_strength: float = 5000.0

@export var fixed_layers: int = 0
@export var no_ground_layers: int = 0


func _ready() -> void:
	super()
	_drop()


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("reset"):
		_drop()


func _drop() -> void:
	var spacing: float = length_m / maxi(nodes[nodes.max_axis_index()] - 1, 1)
	var centre: Vector3 = global_position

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

				var layer: int = cell[nodes.max_axis_index()]
				sim.set_node_fixed(node, layer < fixed_layers)
				sim.set_node_ignores_ground(node, layer < no_ground_layers)

				cells.append(cell)

	var long_axis: int = nodes.max_axis_index()

	for a in cells.size():
		for b in range(a + 1, cells.size()):
			if (cells[a] - cells[b]).length_squared() <= 3:
				var beam: int = sim.add_beam(a, b, spring, damp)

				var joint: bool = (
					part_from > 0
					and (cells[a][long_axis] < part_from) != (cells[b][long_axis] < part_from)
				)
				sim.set_beam_limits(beam, deform, part_strength if joint else strength, plastic)
				sim.set_beam_damp_cutoff(beam, damp_cutoff_hz)

				if joint:
					sim.set_beam_break_group(beam, &"end")

	if self_collision:
		_add_skin(sim)

	simulate(sim)


func _add_skin(sim: SoftBodySim) -> void:
	for axis: int in 3:
		var u: int = (axis + 1) % 3
		var v: int = (axis + 2) % 3

		var sides: Array[int] = [0, nodes[axis] - 1]
		var cut: bool = (
			axis == nodes.max_axis_index() and part_from > 1 and part_from < nodes[axis] - 1
		)

		if cut:
			sides.append_array([part_from - 1, part_from])

		for side: int in sides:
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

					if side == 0 or (cut and side == part_from):
						sim.add_triangle(corner, opposite, along_u)
						sim.add_triangle(corner, along_v, opposite)
					else:
						sim.add_triangle(corner, along_u, opposite)
						sim.add_triangle(corner, opposite, along_v)


func _node_at(cell: Vector3i) -> int:
	return (cell.x * nodes.y + cell.y) * nodes.z + cell.z
