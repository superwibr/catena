class_name AcrobatRigController
extends Node3D

@export var pelvis: RigidBody3D
@export var left_leg: PegLegIK
@export var right_leg: PegLegIK
@export var ground_mask: int = 0b10

@export_group("Gait & Slope")
@export var step_frequency: float = 2.1
@export var stride_length: float = 0.28
@export var base_step_height: float = 0.14
@export var slope_hike_gain: float = 0.9
@export var crouch_ratio: float = 0.88

@export_group("Balance Assist")
@export var upright_kp: float = 40.0
@export var upright_kd: float = 28.0
@export var upright_damp: float = 0.9

var move_input: Vector3 = Vector3.ZERO # World-space XZ desired direction.
var override_mode: JointMotorDriver.Mode = JointMotorDriver.Mode.ACTIVE
var _all_joints: Array[JointMotorDriver] = []
var _phase: float = 0.0
var _stance_world_pos: Dictionary = {} # PegLegIK -> Vector3

func _ready() -> void:
	pelvis.can_sleep = false
	for leg in [left_leg, right_leg]:
		_all_joints.append(leg.hip_joint)
		_all_joints.append(leg.knee_joint)

func set_rig_mode(new_mode: JointMotorDriver.Mode) -> void:
	override_mode = new_mode
	for j in _all_joints:
		j.set_mode(new_mode)

func _physics_process(delta: float) -> void:
	if override_mode == JointMotorDriver.Mode.RAGDOLL:
		return

	_apply_upright_assist()

	var horiz_speed: float = Vector2(move_input.x, move_input.z).length()
	if horiz_speed > 0.05:
		_phase = fposmod(_phase + delta * step_frequency * TAU, TAU)
	# else:
	# 	# Bleed the phase to the nearest stride boundary (0 or PI)
	# 	# so whichever foot is mid-swing finishes planting, then
	# 	# both feet stop moving.
	# 	var target := 0.0 if _phase < PI else PI
	# 	var step := delta * step_frequency * TAU
	# 	if abs(_phase - target) < step:
	# 		_phase = target
	# 	else:
	# 		_phase = move_toward(_phase, target, step)

	_update_leg(left_leg, _phase, horiz_speed)
	_update_leg(right_leg, fposmod(_phase + PI, TAU), horiz_speed)

func _update_leg(leg: PegLegIK, phase: float, speed_factor: float) -> void:
	var nominal_height: float = leg.total_reach() * crouch_ratio
	var in_swing: bool = speed_factor > 0.05 and phase < PI
	var swing_t: float = phase / PI if in_swing else 0.0
	var stride_offset: float = (
		lerpf(-0.5, 0.5, swing_t) if in_swing
		else lerpf(0.5, -0.5, (phase - PI) / PI)
	) * stride_length * speed_factor

	var yb: Basis = _yaw_basis()
	var com: Vector3 = _compute_world_com()
	var side_sign: float = -1.0 if leg == left_leg else 1.0
	var ideal_xz := Vector3(com.x, 0.0, com.z) + yb.z * (0.15 * side_sign) + yb.x * stride_offset

	var ray_top_y: float = leg.hip_world().y + 0.35
	var max_ray_dist: float = leg.total_reach() + 0.45
	var hit: Dictionary = _raycast_ground(Vector3(ideal_xz.x, ray_top_y, ideal_xz.z), max_ray_dist)

	if hit.is_empty():
		# Airborne: forget old stance anchor and hang leg naturally under this hip.
		_stance_world_pos.erase(leg)
		leg.foot_target.global_position = leg.hip_world() + Vector3.DOWN * nominal_height
		leg.knee_pole.global_position = leg.hip_world() + yb.x * 0.45 + Vector3.DOWN * 0.1
		leg.solve_to_target()
		return

	var ground_y: float = hit["position"].y
	if not _stance_world_pos.has(leg):
		_stance_world_pos[leg] = Vector3(ideal_xz.x, ground_y, ideal_xz.z)

	var drift: float = Vector2(
		ideal_xz.x - _stance_world_pos[leg].x,
		ideal_xz.z - _stance_world_pos[leg].z
	).length()

	if in_swing or drift > 0.18:
		_stance_world_pos[leg] = Vector3(ideal_xz.x, ground_y, ideal_xz.z)

	var planted: Vector3 = _stance_world_pos[leg]
	var raw_rise: float = planted.y - (leg.hip_world().y - nominal_height)
	var slope_rise: float = clampf(raw_rise, 0.0, 0.35) if in_swing else 0.0
	var lift: float = sin(swing_t * PI) * (base_step_height + slope_rise * slope_hike_gain) if in_swing else 0.0

	leg.foot_target.global_position = planted + Vector3.UP * lift

	var pole_hike: float = slope_rise * 1.1 + lift * 0.65
	leg.knee_pole.global_position = leg.hip_world() + yb.x * (0.45 + pole_hike * 0.4) + Vector3.UP * (-0.1 + pole_hike)

	leg.solve_to_target()

func _yaw_basis() -> Basis:
	var fwd := Vector3(pelvis.global_basis.x.x, 0.0, pelvis.global_basis.x.z)
	fwd = fwd.normalized() if fwd.length_squared() > 1e-6 else Vector3.RIGHT
	var up := Vector3.UP
	var right := fwd.cross(up).normalized() # +X forward, +Y up -> +Z right
	return Basis(fwd, up, right)

func _compute_world_com() -> Vector3:
	var weighted := Vector3.ZERO
	var total_mass := 0.0
	for body in [
		pelvis,
		left_leg.thigh_body, left_leg.shin_body,
		right_leg.thigh_body, right_leg.shin_body,
	]:
		weighted += body.global_position * body.mass
		total_mass += body.mass
	return weighted / total_mass if total_mass > 0.0 else pelvis.global_position


func _raycast_ground(origin: Vector3, max_dist: float) -> Dictionary:
	var query := PhysicsRayQueryParameters3D.create(
		origin,
		origin + Vector3.DOWN * max_dist,
		ground_mask
	)
	query.exclude = [
		pelvis.get_rid(),
		left_leg.thigh_body.get_rid(),
		left_leg.shin_body.get_rid(),
		right_leg.thigh_body.get_rid(),
		right_leg.shin_body.get_rid(),
	]
	return get_world_3d().direct_space_state.intersect_ray(query)


func _apply_upright_assist() -> void:
	var q_tilt := Quaternion(pelvis.global_basis.y, Vector3.UP)
	if q_tilt.w < 0.0:
		q_tilt = -q_tilt

	var angle: float = q_tilt.get_angle()
	var tilt_err: Vector3 = Vector3.ZERO if angle < 0.0001 else q_tilt.get_axis() * angle

	var ang_vel: Vector3 = pelvis.angular_velocity
	var pitch_roll_vel: Vector3 = ang_vel - Vector3.UP * ang_vel.dot(Vector3.UP)

	var torque: Vector3 = tilt_err * upright_kp - pitch_roll_vel * upright_kd
	var yaw_speed: float = pelvis.angular_velocity.dot(Vector3.UP)
	var yaw_damp_torque: Vector3 = -Vector3.UP * yaw_speed * (upright_kd * 1.5)
	var fwd_axis: Vector3 = pelvis.global_basis.x.normalized()
	var roll_err: float = tilt_err.dot(fwd_axis)
	var roll_vel: float = pitch_roll_vel.dot(fwd_axis)
	torque += fwd_axis * (roll_err * upright_kp * 1.5 - roll_vel * upright_kd)
	pelvis.apply_torque((torque + yaw_damp_torque).limit_length(250.0))
