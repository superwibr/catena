class_name LimbRig
extends RefCounted
## Poses the visual arms and legs each frame. Pure visuals — never applies
## forces. Reads state from WinchSystem / FeetSystem and aims the IK.


var arm_left: Node3D
var arm_right: Node3D
var leg_left: Node3D
var leg_right: Node3D

var shoulder_left: Node3D
var shoulder_right: Node3D
var hip_left: Node3D
var hip_right: Node3D


func setup(arms: Array, legs: Array, shoulders: Array, hips: Array) -> void:
	arm_left = arms[0]
	arm_right = arms[1]
	leg_left = legs[0]
	leg_right = legs[1]

	shoulder_left = shoulders[0]
	shoulder_right = shoulders[1]
	hip_left = hips[0]
	hip_right = hips[1]


func pose(body_transform: Transform3D, winches: WinchSystem, feet: FeetSystem) -> void:
	var basis := body_transform.basis
	var body_position := body_transform.origin

	_pose_arm(arm_left, shoulder_left, winches.winches[0], body_position, basis, -1.0)
	_pose_arm(arm_right, shoulder_right, winches.winches[1], body_position, basis, 1.0)

	var foot_targets := feet.foot_targets(body_transform)

	_pose_leg(leg_left, hip_left, foot_targets[0], basis)
	_pose_leg(leg_right, hip_right, foot_targets[1], basis)


func hand_positions() -> Array[Vector3]:
	return [arm_left.hand_position(), arm_right.hand_position()]


func _pose_arm(arm: Node3D, shoulder: Node3D, winch: WinchSystem.Winch, body_position: Vector3, basis: Basis, side: float) -> void:
	var root := shoulder.global_position

	if winch.attached:
		# Reach for the anchor; elbow bends inward toward the body.
		var pole := root + (body_position - root) * 0.6 + basis * Vector3(0.0, -0.3, 0.0)
		var grip := 0.35
		if winch.reeling_in:
			grip = 1.0
		arm.pose(root, winch.point, pole, grip)
	else:
		# Relaxed rest pose at the side — not a forward-facing turret.
		var rest_target := root + basis * Vector3(side * 0.18, -0.5, -0.28)
		var pole := root + basis * Vector3(side * 0.35, -0.1, 0.25)
		arm.pose(root, rest_target, pole, 0.0)


func _pose_leg(leg: Node3D, hip: Node3D, foot_target: Vector3, basis: Basis) -> void:
	var root := hip.global_position
	# Knees bend forward (local -Z).
	var pole := root + basis * Vector3(0.0, -0.2, -0.6)
	leg.pose(root, foot_target, pole)