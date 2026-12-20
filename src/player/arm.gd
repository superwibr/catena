extends Node3D
## Visual arm. Posed every frame by LimbRig using two-bone IK.
## When attached to a hook it reaches for the anchor; the hand curls
## inward ("grabs") while reeling. When free it rests at the side.

@export var upper_length: float = 0.45
@export var lower_length: float = 0.45

@onready var upper_segment: MeshInstance3D = $Upper
@onready var lower_segment: MeshInstance3D = $Lower
@onready var hand: MeshInstance3D = $Hand


func pose(root: Vector3, target: Vector3, pole: Vector3, grip: float) -> void:
	var reach := upper_length + lower_length
	var reachable_target := IK.clamped_target(root, target, reach * 0.999)
	var elbow := IK.solve_elbow(root, reachable_target, upper_length, lower_length, pole)

	Geom.place_segment(upper_segment, root, elbow)
	Geom.place_segment(lower_segment, elbow, reachable_target)

	hand.global_position = reachable_target

	# Grip curls the hand toward the shoulder as you reel in.
	hand.look_at(root, Vector3.UP)
	hand.rotate_object_local(Vector3.RIGHT, grip * 1.2)


func hand_position() -> Vector3:
	return hand.global_position