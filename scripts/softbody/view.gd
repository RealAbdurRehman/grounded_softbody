class_name SoftBodyView
extends Node3D

const NODE_RADIUS: float = 0.055
const BEAM_RADIUS: float = 0.024
const BROKEN_RADIUS: float = 0.006

const COLOR_FADE_S: float = 0.2
const FULL_COLOR_FORCE: float = 40000.0

const NODE_COLOR := Color(0.22, 0.23, 0.25)
const ASLEEP_COLOR := Color(0.36, 0.43, 0.55)
const REST_COLOR := Color(0.7, 0.66, 0.6)

const SQUASHED_COLOR := Color(0.85, 0.24, 0.14)
const STRETCHED_COLOR := Color(0.15, 0.42, 0.85)
const GRABBED_COLOR := Color(1.0, 0.66, 0.12)
const BENT_COLOR := Color(0.42, 0.25, 0.17)
const BROKEN_COLOR := Color(0.55, 0.1, 0.08)
const SUPPORT_COLOR := Color(0.33, 0.5, 0.38)
const ROPE_COLOR := Color(0.72, 0.52, 0.24)

var sim: SoftBodySim

var show_broken: bool = false

var _nodes: MultiMesh
var _beams: MultiMesh

var _asleep: bool = false


func _ready() -> void:
	var sphere := SphereMesh.new()
	sphere.radius = 1.0
	sphere.height = 2.0

	sphere.rings = 12
	sphere.radial_segments = 24

	var cylinder := CylinderMesh.new()
	cylinder.top_radius = 1.0
	cylinder.bottom_radius = 1.0
	cylinder.height = 1.0

	cylinder.radial_segments = 16
	cylinder.rings = 0

	_nodes = _add_instances(sphere, 0.6, 0.98)
	_beams = _add_instances(cylinder, 0.8, 0.84)


func _process(delta: float) -> void:
	if sim == null or sim.has_exploded():
		return

	var asleep: bool = sim.is_asleep()
	if asleep and _asleep:
		return

	_asleep = asleep

	var color: Color = ASLEEP_COLOR if asleep else NODE_COLOR
	_fill(_nodes, sim.get_node_buffer(NODE_RADIUS, color, GRABBED_COLOR))

	_fill(
		_beams,
		sim.get_beam_buffer(
			BEAM_RADIUS,
			FULL_COLOR_FORCE,
			REST_COLOR,
			SQUASHED_COLOR,
			STRETCHED_COLOR,
			BENT_COLOR,
			BROKEN_COLOR,
			BROKEN_RADIUS if show_broken else 0.0,
			SUPPORT_COLOR,
			ROPE_COLOR,
		),
	)

	sim.fade_beam_peaks(exp(-delta / COLOR_FADE_S))


func _add_instances(mesh: PrimitiveMesh, metallic: float, roughness: float) -> MultiMesh:
	var material := StandardMaterial3D.new()
	material.vertex_color_use_as_albedo = true
	material.vertex_color_is_srgb = true

	material.metallic = metallic
	material.roughness = roughness

	mesh.material = material

	var multimesh := MultiMesh.new()
	multimesh.transform_format = MultiMesh.TRANSFORM_3D
	multimesh.use_colors = true

	multimesh.mesh = mesh

	var instance := MultiMeshInstance3D.new()
	instance.multimesh = multimesh
	instance.top_level = true

	add_child(instance)

	return multimesh


func _fill(multimesh: MultiMesh, buffer: PackedFloat32Array) -> void:
	var count: int = floori(buffer.size() / 16.0)
	if multimesh.instance_count != count:
		multimesh.instance_count = count

	if count > 0:
		multimesh.buffer = buffer
