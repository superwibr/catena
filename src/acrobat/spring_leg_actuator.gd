class_name SpringLegActuator
extends Node3D

@export var pelvis: RigidBody3D
@export var thigh_body: RigidBody3D
@export var shin_body: RigidBody3D
@export var hip_joint: Joint3D
@export var knee_joint: Joint3D
@export var foot_marker: Marker3D
@export var side_sign: float = -1.0 ## -1.0 for left (-Z), +1.0 for right (+Z).

@export_group("Axial Leg Spring")
@export var leg_omega: float = 9.0
@export var leg_zeta: float = 0.88
@export var friction_mu: float = 0.90

@export_group("Foot Guide Spring")
@export var guide_kp: float = 150.0
@export var guide_kd: float = 18.0
@export var max_guide_force: float = 130.0

@export_group("Knee Aim Spring (+X forward)")
@export var knee_kp: float = 24.0
@export var knee_kd: float = 3.5
@export var max_knee_torque: float = 40.0

var _hip_on_thigh: Vector3
var _knee_on_thigh: Vector3
var _knee_on_shin: Vector3
var _tip_on_shin: Vector3
var rest_hip_offset_local: Vector3
var total_reach: float

## Written each physics tick by the active controller or rope/climb system.
var target_world: Vector3 = Vector3.ZERO
var desired_length: float = 1.5
var support_active: bool = false
var guide_active: bool = true ## Set false on ropes/holds when external logic owns the foot.
var allow_tension: bool = false ## Set true when latched onto an overhang/climbing hold.

func _ready() -> void:
	_hip_on_thigh = thigh_body.to_local(hip_joint.global_position)
	_knee_on_thigh = thigh_body.to_local(knee_joint.global_position)
	_knee_on_shin = shin_body.to_local(knee_joint.global_position)
	_tip_on_shin = shin_body.to_local(foot_marker.global_position)
	rest_hip_offset_local = pelvis.to_local(hip_joint.global_position)
	total_reach = _hip_on_thigh.distance_to(_knee_on_thigh) + _knee_on_shin.distance_to(_tip_on_shin)
	target_world = tip_world()
	desired_length = total_reach * 0.92

func hip_world() -> Vector3:
	return thigh_body.to_global(_hip_on_thigh)

func tip_world() -> Vector3:
	return shin_body.to_global(_tip_on_shin)

func apply_forces(forward_xz: Vector3, share_mass: float) -> void:
	# 1. Axial hip-to-foot spring (equal and opposite: Newton's 3rd law).
	if support_active:
		var hip: Vector3 = hip_world()
		var tip: Vector3 = tip_world()
		var vertical_span: float = hip.y - tip.y
		var k: float = share_mass * leg_omega * leg_omega
		var d: float = 2.0 * leg_zeta * share_mass * leg_omega
		var rel_vy: float = pelvis.linear_velocity.y - shin_body.linear_velocity.y
		var raw_push: float = share_mass * 9.8 + (desired_length - vertical_span) * k - rel_vy * d
		var fy: float = raw_push if allow_tension else maxf(0.0, raw_push)

		# Horizontal restoring force pulls the pelvis back OVER the planted foot (not away from it!).
		var horiz_err := Vector3(tip.x - hip.x, 0.0, tip.z - hip.z)
		var horiz_vel := Vector3(pelvis.linear_velocity.x - shin_body.linear_velocity.x, 0.0, pelvis.linear_velocity.z - shin_body.linear_velocity.z)
		var f_t: Vector3 = horiz_err * (k * 0.25) - horiz_vel * (d * 0.35)
		if not allow_tension:
			var max_t: float = friction_mu * fy
			if f_t.length() > max_t and f_t.length_squared() > 1e-8:
				f_t = f_t.normalized() * max_t

		var f := Vector3(f_t.x, fy, f_t.z).limit_length(share_mass * 35.0)
		pelvis.apply_central_force(f)
		shin_body.apply_force(-f, tip - shin_body.global_position)


	# 2. Foot guide spring (disabled cleanly when a rope or hold drives the foot).
	if guide_active:
		var tip: Vector3 = tip_world()
		var err: Vector3 = target_world - tip
		var guide_f: Vector3 = (err * guide_kp - shin_body.linear_velocity * guide_kd).limit_length(max_guide_force)
		shin_body.apply_force(guide_f, tip - shin_body.global_position)

	# 3. Knee-aim angular spring keeping hinge +Z orthogonal to +X forward.
	var desired_z: Vector3 = forward_xz.cross(Vector3.UP).normalized()
	var current_z: Vector3 = thigh_body.global_basis.z.normalized()
	var twist_err: Vector3 = current_z.cross(desired_z)
	var twist_tau: Vector3 = twist_err * knee_kp - thigh_body.angular_velocity * knee_kd
	thigh_body.apply_torque(twist_tau.limit_length(max_knee_torque))
