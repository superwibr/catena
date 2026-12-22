class_name PegLegIK
extends Node3D

@export var pelvis: RigidBody3D
@export var thigh_body: RigidBody3D
@export var shin_body: RigidBody3D
@export var hip_joint: JointMotorDriver
@export var knee_joint: JointMotorDriver
@export var foot_target: Marker3D
@export var knee_pole: Marker3D

# Anchors in body-local frames. Captured once at rest.
var _hip_on_thigh: Vector3
var _knee_on_thigh: Vector3
var _knee_on_shin: Vector3
var _tip_on_shin: Vector3
var thigh_length: float
var shin_length: float
var rest_hip_offset_local: Vector3 = Vector3.ZERO

func _ready() -> void:
	# The joint node's initial world transform is the anchor pose.
	_hip_on_thigh  = thigh_body.to_local(hip_joint.global_position)
	_knee_on_thigh = thigh_body.to_local(knee_joint.global_position)
	_knee_on_shin  = shin_body.to_local(knee_joint.global_position)
	_tip_on_shin   = shin_body.to_local(foot_target.global_position)
	thigh_length = _hip_on_thigh.distance_to(_knee_on_thigh)
	shin_length  = _knee_on_shin.distance_to(_tip_on_shin)

	rest_hip_offset_local = pelvis.to_local(hip_joint.global_position)

func hip_world()  -> Vector3: return thigh_body.to_global(_hip_on_thigh)
func knee_world() -> Vector3: return shin_body.to_global(_knee_on_shin)
func tip_world()  -> Vector3: return shin_body.to_global(_tip_on_shin)

func total_reach() -> float:
	return thigh_length + shin_length

func solve_to_target() -> void:
	var hip_pos: Vector3 = hip_world()
	var to_target: Vector3 = foot_target.global_position - hip_pos
	var raw_dist: float = to_target.length()
	if raw_dist < 0.0001:
		return

	var min_dist: float = absf(thigh_length - shin_length) + 0.015
	var max_dist: float = (thigh_length + shin_length) - 0.015
	var dist: float = clampf(raw_dist, min_dist, max_dist)
	var dir: Vector3 = to_target / raw_dist

	var to_pole: Vector3 = knee_pole.global_position - hip_pos
	var bend_normal: Vector3 = (to_pole - dir * to_pole.dot(dir))
	if bend_normal.length_squared() < 1e-6:
		bend_normal = -pelvis.global_basis.z
	bend_normal = bend_normal.normalized()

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
