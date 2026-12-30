class_name GroundType
extends PhysicsMaterial

@export var still_grip: float = 1.2

@export var stribeck_speed: float = 6.0
@export var speed_grip: float = 0.01


static func values(material: PhysicsMaterial) -> Vector4:
	var ground := material as GroundType
	if ground:
		return Vector4(ground.still_grip, ground.friction, ground.stribeck_speed, ground.speed_grip)

	if material:
		return Vector4(material.friction, material.friction, 1.0, 0.0)

	return Vector4(-1.0, 0.0, 0.0, 0.0)
