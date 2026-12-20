extends Node3D
## Visual leg. Posed by LimbRig. The foot is the end effector;
## FeetSystem decides where it should be (piton, cable, or dangling).

@export var upper_length: float = 0.5
@export var lower_length: float = 0.5

@onready var upper_segment: MeshInstance3D = $Upper
@onready var lower_segment: MeshInstance3D = $Lower
@onready var foot: MeshInstance3D = $Foot


func pose(root: Vector3, target: Vector3, pole: Vector3) -> void:
	var reach := upper_length + lower_length
	var reachable_target := IK.clamped_target(root, target, reach * 0.999)
	var knee := IK.solve_elbow(root, reachable_target, upper_length, lower_length, pole)

	Geom.place_segment(upper_segment, root, knee)
	Geom.place_segment(lower_segment, knee, reachable_target)

	foot.global_position = reachable_target
	foot.look_at(root, Vector3.UP)