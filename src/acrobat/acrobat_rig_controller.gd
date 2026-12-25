class_name AcrobatRigController
extends Node3D

@export var pelvis: RigidBody3D
@export var left_leg: PegLegIK
@export var right_leg: PegLegIK
@export var simbicon: SimbiconController
@export var ground_mask: int = 0b10

@export_group("Torso PD")
@export var torso_kp: float = 120.0
@export var torso_kd: float = 80.0
@export var max_torso_torque: float = 400.0

@export_group("Joint Force Profiles")
@export var stance_kp: float = 28.0
@export var stance_force_limit: float = 600.0
@export var swing_kp: float = 11.0
@export var swing_force_limit: float = 140.0
@export var panic_kp: float = 9.0
@export var panic_force_limit: float = 110.0

@export_group("Panic Tuck")
@export var enable_panic: bool = false
@export var panic_tilt_deg: float = 52.0
@export var panic_height_ratio: float = 0.42
@export var recover_tilt_deg: float = 24.0
@export var recover_height_ratio: float = 0.56
@export var panic_recover_time: float = 0.25
@export var tuck_reach_ratio: float = 0.48
@export var tuck_side_offset: float = 0.16

@export_group("Knee poles")
@export var stance_pole_forward: float = 0.35
@export var swing_pole_forward: float = 0.55
@export var pole_drop: float = 0.10

## World-space XZ desired movement direction. Set by input.
var move_input: Vector3 = Vector3.ZERO

var override_mode: JointMotorDriver.Mode = JointMotorDriver.Mode.ACTIVE
var is_panicking: bool = false

var _all_joints: Array[JointMotorDriver] = []
var _simbicon_initialized: bool = false
var _recover_timer: float = 0.0

func _ready() -> void:
	pelvis.can_sleep = false
	for leg in [left_leg, right_leg]:
		_all_joints.append(leg.hip_joint)
		_all_joints.append(leg.knee_joint)

func set_rig_mode(new_mode: JointMotorDriver.Mode) -> void:
	override_mode = new_mode
	for joint in _all_joints:
		joint.set_mode(new_mode)

func _physics_process(delta: float) -> void:
	if override_mode == JointMotorDriver.Mode.RAGDOLL:
		return
	if simbicon == null:
		return

	var forward: Vector3 = _forward_xz()
	var right: Vector3 = forward.cross(Vector3.UP).normalized()

	var com_state: Dictionary = _compute_com_state()
	var com: Vector3 = com_state.pos
	var com_velocity: Vector3 = com_state.vel

	var ground_y: float = _ground_y_below(com)

	if _update_panic_state(delta, ground_y):
		_run_panic_tuck(forward, right)
		return

	simbicon.desired_velocity = Vector3(move_input.x, 0.0, move_input.z)

	if not _simbicon_initialized:
		simbicon.reset(left_leg.tip_world(), right_leg.tip_world(), ground_y, com, forward, right)
		_simbicon_initialized = true

	var command: Dictionary = simbicon.update(
		delta,
		com,
		com_velocity,
		forward,
		right,
		ground_y,
		left_leg.tip_world(),
		right_leg.tip_world()
	)

	if command.is_standing:
		_set_leg_profile(left_leg, stance_kp, stance_force_limit)
		_set_leg_profile(right_leg, stance_kp, stance_force_limit)
		left_leg.foot_target.global_position = command.left_target
		right_leg.foot_target.global_position = command.right_target
		_place_pole(left_leg, forward, stance_pole_forward, pole_drop)
		_place_pole(right_leg, forward, stance_pole_forward, pole_drop)
	else:
		var swing_leg: PegLegIK = right_leg if command.swing_is_right else left_leg
		var stance_leg: PegLegIK = left_leg if command.swing_is_right else right_leg

		_set_leg_profile(stance_leg, stance_kp, stance_force_limit)
		_set_leg_profile(swing_leg, swing_kp, swing_force_limit)

		stance_leg.foot_target.global_position = command.stance_foot
		swing_leg.foot_target.global_position = command.swing_target

		_place_pole(stance_leg, forward, stance_pole_forward, pole_drop)
		_place_pole(
			swing_leg,
			forward,
			lerpf(stance_pole_forward, swing_pole_forward, command.swing_t),
			pole_drop - 0.08 * command.swing_t
		)

	left_leg.solve_to_target()
	right_leg.solve_to_target()

	_apply_torso_pd(command.torso_pitch, command.torso_roll, forward, right)

# ----------------------------------------------------------------------
#  Panic tuck and recovery
# ----------------------------------------------------------------------

func _update_panic_state(delta: float, ground_y: float) -> bool:
	if !enable_panic:
		is_panicking = false
		return is_panicking

	var tilt_deg: float = rad_to_deg(acos(clampf(pelvis.global_basis.y.dot(Vector3.UP), -1.0, 1.0)))
	var reach: float = maxf(left_leg.total_reach(), right_leg.total_reach())
	var height_above_ground: float = pelvis.global_position.y - ground_y

	if not is_panicking:
		if tilt_deg > panic_tilt_deg or height_above_ground < reach * panic_height_ratio:
			is_panicking = true
			_recover_timer = 0.0
		return is_panicking

	var upright_ok: bool = tilt_deg < recover_tilt_deg
	var height_ok: bool = height_above_ground > reach * recover_height_ratio
	if upright_ok and height_ok:
		_recover_timer += delta
		if _recover_timer >= panic_recover_time:
			is_panicking = false
			_recover_timer = 0.0
			simbicon.reset(left_leg.tip_world(), right_leg.tip_world(), ground_y)
			_simbicon_initialized = true
	else:
		_recover_timer = 0.0

	return is_panicking

func _run_panic_tuck(forward: Vector3, right: Vector3) -> void:
	_set_leg_profile(left_leg, panic_kp, panic_force_limit)
	_set_leg_profile(right_leg, panic_kp, panic_force_limit)

	var tuck_len_l: float = left_leg.total_reach() * tuck_reach_ratio
	var tuck_len_r: float = right_leg.total_reach() * tuck_reach_ratio

	# Tuck both feet compactly underneath the hips with knees aimed along +X forward.
	left_leg.foot_target.global_position = (
		left_leg.hip_world()
		- right * tuck_side_offset
		+ Vector3.DOWN * tuck_len_l
	)
	right_leg.foot_target.global_position = (
		right_leg.hip_world()
		+ right * tuck_side_offset
		+ Vector3.DOWN * tuck_len_r
	)

	_place_pole(left_leg, forward, swing_pole_forward, 0.0)
	_place_pole(right_leg, forward, swing_pole_forward, 0.0)

	left_leg.solve_to_target()
	right_leg.solve_to_target()

	_apply_torso_pd(0.0, 0.0, forward, right)

# ----------------------------------------------------------------------
#  Bases, profiles, and COM
# ----------------------------------------------------------------------

func _set_leg_profile(leg: PegLegIK, joint_kp: float, joint_force_limit: float) -> void:
	leg.hip_joint.set_motor_profile(joint_kp, joint_force_limit)
	leg.knee_joint.set_motor_profile(joint_kp, joint_force_limit)

func _forward_xz() -> Vector3:
	var f: Vector3 = pelvis.global_basis.x
	f.y = 0.0
	if f.length_squared() < 1e-6:
		return Vector3.RIGHT
	return f.normalized()

func _compute_com_state() -> Dictionary:
	var weighted_pos: Vector3 = Vector3.ZERO
	var weighted_vel: Vector3 = Vector3.ZERO
	var total_mass: float = 0.0

	for body in [
		pelvis,
		left_leg.thigh_body,
		left_leg.shin_body,
		right_leg.thigh_body,
		right_leg.shin_body,
	]:
		weighted_pos += body.global_position * body.mass
		weighted_vel += body.linear_velocity * body.mass
		total_mass += body.mass

	if total_mass <= 0.0:
		return {"pos": pelvis.global_position, "vel": Vector3.ZERO}
	return {
		"pos": weighted_pos / total_mass,
		"vel": weighted_vel / total_mass,
	}

# ----------------------------------------------------------------------
#  Ground
# ----------------------------------------------------------------------

func _ground_y_below(point: Vector3) -> float:
	var origin := Vector3(point.x, point.y + 0.5, point.z)
	var query := PhysicsRayQueryParameters3D.create(
		origin,
		origin + Vector3.DOWN * 5.0,
		ground_mask
	)
	query.exclude = [
		pelvis.get_rid(),
		left_leg.thigh_body.get_rid(),
		left_leg.shin_body.get_rid(),
		right_leg.thigh_body.get_rid(),
		right_leg.shin_body.get_rid(),
	]

	var hit: Dictionary = get_world_3d().direct_space_state.intersect_ray(query)
	if hit.is_empty():
		return 0.0
	return hit["position"].y

# ----------------------------------------------------------------------
#  Torso PD
# ----------------------------------------------------------------------

func _apply_torso_pd(
	pitch: float,
	roll: float,
	forward: Vector3,
	right: Vector3
) -> void:
	var desired_up: Vector3 = Vector3.UP
	desired_up = desired_up.rotated(right, -pitch)
	desired_up = desired_up.rotated(forward, roll).normalized()

	var q_tilt := Quaternion(pelvis.global_basis.y.normalized(), desired_up)
	if q_tilt.w < 0.0:
		q_tilt = -q_tilt

	var angle: float = q_tilt.get_angle()
	var axis: Vector3 = Vector3.UP
	if angle > 0.0001:
		var sine: float = sqrt(maxf(0.0, 1.0 - q_tilt.w * q_tilt.w))
		if sine > 0.0001:
			axis = Vector3(q_tilt.x, q_tilt.y, q_tilt.z) / sine

	var ang_vel: Vector3 = pelvis.angular_velocity
	var yaw_vel: Vector3 = Vector3.UP * ang_vel.dot(Vector3.UP)
	var tilt_vel: Vector3 = ang_vel - yaw_vel

	var torque: Vector3 = axis * angle * torso_kp - tilt_vel * torso_kd - yaw_vel * (torso_kd * 0.6)
	pelvis.apply_torque(torque.limit_length(max_torso_torque))


func _place_pole(leg: PegLegIK, forward: Vector3, forward_amount: float, drop: float) -> void:
	leg.knee_pole.global_position = (
		leg.hip_world()
		+ forward * forward_amount
		+ Vector3.DOWN * drop
	)
