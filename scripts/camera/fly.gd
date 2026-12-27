extends Camera3D

@export var speed_mps: float = 12.0
@export var fast_multiplier: float = 3.0

@export var look_sensitivity: float = 0.003


func _process(delta: float) -> void:
	var flat := Vector3(_axis(KEY_A, KEY_D), 0.0, _axis(KEY_W, KEY_S))
	var move: Vector3 = basis * flat + Vector3.UP * _axis(KEY_Q, KEY_E)

	var speed: float = speed_mps
	if Input.is_physical_key_pressed(KEY_SHIFT):
		speed *= fast_multiplier

	position += move.normalized() * speed * delta


func _unhandled_input(event: InputEvent) -> void:
	if event is InputEventMouseButton and event.button_index == MOUSE_BUTTON_MASK_RIGHT:
		Input.mouse_mode = Input.MOUSE_MODE_CAPTURED if event.pressed else Input.MOUSE_MODE_VISIBLE

	if event is InputEventMouseMotion and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		rotation.y -= event.relative.x * look_sensitivity
		rotation.x = clampf(rotation.x - event.relative.y * look_sensitivity, -1.5, 1.5)


func _axis(negative: Key, positive: Key) -> float:
	return float(Input.is_physical_key_pressed(positive)) - float(
		Input.is_physical_key_pressed(negative)
	)
