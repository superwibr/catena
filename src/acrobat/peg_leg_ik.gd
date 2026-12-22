class_name PegLegIK
extends Node3D

@export var pelvis: RigidBody3D
@export var hip_joint: JointMotorDriver
@export var knee_joint: JointMotorDriver
@export var peg_tip_marker: Marker3D
@export var foot_target: Marker3D
@export var knee_pole: Marker3D

var thigh_length: float = 0.0
var shin_length: float = 0.0
var rest_hip_offset_local: Vector3 = Vector3.ZERO

func _ready() -> void:
	recompute_dimensions()

func recompute_dimensions() -> void:
	thigh_length = hip_joint.global_position.distance_to(knee_joint.global_position)
	shin_length = knee_joint.global_position.distance_to(peg_tip_marker.global_position)
	rest_hip_offset_local = pelvis.to_local(hip_joint.global_position)

func total_reach() -> float:
	return thigh_length + shin_length

func solve_to_target() -> void:
	var hip_pos: Vector3 = hip_joint.global_position
	var to_target: Vector3 = foot_target.global_position - hip_pos
	var raw_dist: float = to_target.length()
	if raw_dist < 0.0001:
		return

	var min_dist: float = absf(thigh_length - shin_length) + 0.015
	var max_dist: float = (thigh_length + shin_length) - 0.015
	var dist: float = clampf(raw_dist, min_dist, max_dist)
	var dir: Vector3 = to_target / raw_dist

	var to_pole: Vector3 = knee_pole.global_position - hip_pos
	var bend_normal: Vector3 = (to_pole - dir * to_pole.dot(dir)).normalized()
	if bend_normal.length_squared() < 0.0001:
		bend_normal = -pelvis.global_basis.z

	# Local +Z aligns with hinge axis (right), -Y runs down the limb.
	var hinge_z: Vector3 = bend_normal.cross(dir).normalized()

	var cos_hip: float = clampf(
		(thigh_length * thigh_length + dist * dist - shin_length * shin_length)
		/ (2.0 * thigh_length * dist),
		-1.0,
		1.0
	)
	var hip_angle: float = acos(cos_hip)

	var thigh_dir: Vector3 = (dir * cos(hip_angle) + bend_normal * sin(hip_angle)).normalized()
	var knee_pos: Vector3 = hip_pos + thigh_dir * thigh_length
	var clamped_tip: Vector3 = hip_pos + dir * dist
	var shin_dir: Vector3 = (clamped_tip - knee_pos).normalized()

	var thigh_basis: Basis = _limb_basis(-thigh_dir, hinge_z)
	var shin_basis: Basis = _limb_basis(-shin_dir, hinge_z)

	hip_joint.set_desired_world_basis(thigh_basis)
	knee_joint.set_desired_world_basis(shin_basis)

func _limb_basis(up_axis: Vector3, z_axis: Vector3) -> Basis:
	var y: Vector3 = up_axis.normalized()
	var z: Vector3 = (z_axis - y * z_axis.dot(y)).normalized()
	var x: Vector3 = y.cross(z).normalized()
	return Basis(x, y, z).orthonormalized()
