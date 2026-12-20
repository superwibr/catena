class_name Piton
extends StaticBody3D
## A wall anchor. The scene supplies the shape and meshes; this script
## registers groups and orients the piton so its tip points along `normal`.
## Feet clip to clip_point(), which sits slightly proud of the wall so the
## capsule clears the surface while hanging.

@export var normal: Vector3 = Vector3.RIGHT


func _ready() -> void:
	collision_layer = 2
	collision_mask = 0

	add_to_group("piton")
	add_to_group("grabbable")

	var up := Vector3.UP
	if absf(normal.normalized().dot(up)) > 0.99:
		up = Vector3.FORWARD

	look_at(global_position + normal, up)


func clip_point() -> Vector3:
	return global_position + (-global_basis.z) * 0.3