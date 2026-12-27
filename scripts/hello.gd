extends Node


func _ready() -> void:
	var sim := SoftBodySim.new()
	sim.hello()
