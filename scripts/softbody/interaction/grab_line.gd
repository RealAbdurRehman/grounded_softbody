class_name SoftBodyGrabLine
extends MeshInstance3D

const RADIUS: float = 0.008


func _ready() -> void:
	var cylinder := CylinderMesh.new()
	cylinder.top_radius = RADIUS
	cylinder.bottom_radius = RADIUS
	cylinder.height = 1.0

	cylinder.radial_segments = 8
	cylinder.rings = 0

	var material := StandardMaterial3D.new()
	material.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	material.albedo_color = SoftBodyView.GRABBED_COLOR

	cylinder.material = material

	mesh = cylinder
	cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF

	top_level = true
	visible = false


func span(from: Vector3, to: Vector3) -> void:
	var along: Vector3 = to - from

	visible = along.length() >= 0.001
	if not visible:
		return

	var turn := Basis(Quaternion(Vector3.UP, along.normalized()))
	global_transform = Transform3D(
		turn * Basis.from_scale(Vector3(1.0, along.length(), 1.0)),
		from + along * 0.5,
	)
