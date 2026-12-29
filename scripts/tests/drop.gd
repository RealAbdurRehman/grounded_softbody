extends SoftBodyRig

@export var nodes := Vector3i(4, 4, 4)
@export var mass_kg: float = 4.0

@export var spring: float = 600000.0

@export var damp: float = 150.0
@export var damp_cutoff_hz: float = 0.0

@export var deform: float = 800.0
@export var strength: float = 2500.0
@export var plastic: float = 0.98

@export var friction: float = 0.8

@export var length_m: float = 1.0
@export var height_m: float = 3.0

@export var tilt_deg: float = 20.0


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

				sim.add_node(centre + offset.rotated(Vector3.BACK, deg_to_rad(tilt_deg)), mass_kg)
				cells.append(cell)

	for a in cells.size():
		for b in range(a + 1, cells.size()):
			if (cells[a] - cells[b]).length_squared() <= 3:
				var beam: int = sim.add_beam(a, b, spring, damp)
				sim.set_beam_limits(beam, deform, strength, plastic)
				sim.set_beam_damp_cutoff(beam, damp_cutoff_hz)

	sim.set_floor(global_position.y + SoftBodyView.NODE_RADIUS, friction)

	simulate(sim)
