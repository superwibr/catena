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
@export var upright_kp: float = 220.0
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
	var rest_hip_world: Vector3 = pelvis.to_global(leg.rest_hip_offset_local)
	var nominal_height: float = leg.total_reach() * crouch_ratio
	var seeking_height: float = leg.total_reach() * (crouch_ratio * 2 - base_step_height)

	# Swing is active for phase in [0, PI]; stance in [PI, TAU].
	var in_swing: bool = phase < PI
	var swing_t: float = phase / PI if in_swing else 0.0
	var stride_offset: float = (
		lerpf(-0.5, 0.5, swing_t) if in_swing
		else lerpf(0.5, -0.5, (phase - PI) / PI)
	) * stride_length * speed_factor

	var fwd: Vector3 = move_input.normalized() if speed_factor > 0.05 else pelvis.global_basis.x
	fwd.y = 0.0
	fwd = fwd.normalized() if fwd.length_squared() > 1e-6 else Vector3.RIGHT # Acrobat's forwards is +X

	var com: Vector3 = _compute_world_com()
	var com_shift: Vector3 = fwd * (com - rest_hip_world).dot(fwd)
	var probe_origin: Vector3 = rest_hip_world + com_shift + fwd * stride_offset + Vector3.UP * 0.35
	var hit_y: float = _raycast_ground_y(probe_origin, seeking_height, rest_hip_world.y - nominal_height)

	# Uphill rise relative to nominal stance height drives knee hiking.
	var slope_rise: float = maxf(0.0, hit_y - (rest_hip_world.y - nominal_height))
	var lift: float = sin(swing_t * PI) * (base_step_height + slope_rise * slope_hike_gain) if in_swing else 0.0

	leg.foot_target.global_position = Vector3(probe_origin.x, hit_y + lift, probe_origin.z)

	# Raise and push the pole forward on uphill swings so the knee hikes cleanly.
	var pole_hike: float = slope_rise * 1.1 + lift * 0.65
	leg.knee_pole.global_position = rest_hip_world + fwd * (0.45 + pole_hike * 0.4) + Vector3.UP * (-0.1 + pole_hike)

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


func _raycast_ground_y(origin: Vector3, max_dist: float, fallback_y: float) -> float:
	var query := PhysicsRayQueryParameters3D.create(origin, origin + Vector3.DOWN * max_dist, ground_mask)
	query.exclude = [pelvis.get_rid()]
	var hit: Dictionary = get_world_3d().direct_space_state.intersect_ray(query)
	return hit["position"].y if not hit.is_empty() else fallback_y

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
	pelvis.apply_torque((torque + yaw_damp_torque).limit_length(250.0))
