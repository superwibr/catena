extends Control

@export var raycast: RayCast3D
@export var reticle: Control
@export var idle_color := Color(1.0, 1.0, 1.0, 0.75)
@export var hit_color := Color(0.2, 1.0, 0.5, 1.0)
@export var interact_group := &"grabbable"

func _physics_process(_delta: float) -> void:
	if raycast == null or reticle == null:
		return

	if raycast.is_colliding():
		var collider := raycast.get_collider()
		var is_target: bool = collider != null and collider.is_in_group(interact_group)
		reticle.modulate = hit_color if is_target else idle_color
		reticle.scale = Vector2.ONE * (1.35 if is_target else 1.0)
	else:
		reticle.modulate = idle_color
		reticle.scale = Vector2.ONE
