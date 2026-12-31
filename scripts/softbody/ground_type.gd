class_name GroundType
extends PhysicsMaterial

@export var still_grip: float = 1.2

@export var stribeck_speed: float = 6.0
@export var speed_grip: float = 0.01

@export_group("Soft ground")
@export var solid_ground_level: float = 0.0

@export var fluid_density: float = 0.0

@export var flow_consistency_index: float = 0.0
@export var flow_behavior_index: float = 1.0

@export var drag_anisotropy: float = 1.0
@export var adhesion_velocity: float = 3.0


func is_soft() -> bool:
	return solid_ground_level > 0.0


func fluid() -> Vector4:
	return Vector4(fluid_density, flow_consistency_index, flow_behavior_index, drag_anisotropy)


func bed() -> Vector2:
	return Vector2(solid_ground_level, adhesion_velocity)


static func values(material: PhysicsMaterial) -> Vector4:
	var ground := material as GroundType
	if ground:
		return Vector4(ground.still_grip, ground.friction, ground.stribeck_speed, ground.speed_grip)

	if material:
		return Vector4(material.friction, material.friction, 1.0, 0.0)

	return Vector4(-1.0, 0.0, 0.0, 0.0)
