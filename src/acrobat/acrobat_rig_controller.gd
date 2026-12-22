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
@export var crouch_ratio: float = 0.75

@export_group("Balance Assist")
@export var upright_kp: float = 220.0
@export var upright_kd: float = 28.0
@export var upright_damp: float = 0.9

var move_input: Vector3 = Vector3.ZERO # World-space XZ desired direction.
var override_mode: JointMotorDriver.Mode = JointMotorDriver.Mode.ACTIVE
var _phase: float = 0.0
var _all_joints: Array[JointMotorDriver] = []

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

	_update_leg(left_leg, _phase, horiz_speed)
	_update_leg(right_leg, fposmod(_phase + PI, TAU), horiz_speed)

func _update_leg(leg: PegLegIK, phase: float, speed_factor: float) -> void:
	var rest_hip_world: Vector3 = pelvis.to_global(leg.rest_hip_offset_local)
	var nominal_height: float = leg.total_reach() * crouch_ratio

	# Swing is active for phase in [0, PI]; stance in [PI, TAU].
	var in_swing: bool = phase < PI
	var swing_t: float = phase / PI if in_swing else 0.0
	var stride_offset: float = (
		lerpf(-0.5, 0.5, swing_t) if in_swing
		else lerpf(0.5, -0.5, (phase - PI) / PI)
	) * stride_length * speed_factor

	var fwd: Vector3 = move_input.normalized() if speed_factor > 0.05 else pelvis.global_basis.x
	fwd.y = 0.0
	fwd = fwd.normalized()

	var probe_origin: Vector3 = rest_hip_world + fwd * stride_offset + Vector3.UP * 0.35
	var hit_y: float = _raycast_ground_y(probe_origin, nominal_height + 0.7, rest_hip_world.y - nominal_height)

	# Uphill rise relative to nominal stance height drives knee hiking.
	var slope_rise: float = maxf(0.0, hit_y - (rest_hip_world.y - nominal_height))
	var lift: float = sin(swing_t * PI) * (base_step_height + slope_rise * slope_hike_gain) if in_swing else 0.0

	leg.foot_target.global_position = Vector3(probe_origin.x, hit_y + lift, probe_origin.z)

	# Raise and push the pole forward on uphill swings so the knee hikes cleanly.
	var pole_hike: float = slope_rise * 1.1 + lift * 0.65
	leg.knee_pole.global_position = rest_hip_world + fwd * (0.45 + pole_hike * 0.4) + Vector3.UP * (-0.1 + pole_hike)

	leg.solve_to_target()

func _raycast_ground_y(origin: Vector3, max_dist: float, fallback_y: float) -> float:
	var query := PhysicsRayQueryParameters3D.create(origin, origin + Vector3.DOWN * max_dist, ground_mask)
	query.exclude = [pelvis.get_rid()]
	var hit: Dictionary = get_world_3d().direct_space_state.intersect_ray(query)
	return hit["position"].y if not hit.is_empty() else fallback_y

func _apply_upright_assist() -> void:
	var desired_up := Vector3.UP

	# Rotate world-up toward the desired up, then apply camera yaw.
	var tilt := Quaternion(Vector3.UP, desired_up)
	var desired_basis := Basis(tilt)# * Basis(Vector3.UP, yaw)

	var error: Quaternion = desired_basis.get_rotation_quaternion() * pelvis.transform.basis.get_rotation_quaternion().inverse()

	if error.w < 0.0:
		error = Quaternion(-error.x, -error.y, -error.z, -error.w)

	var angle := 2.0 * acos(clampf(error.w, -1.0, 1.0))
	var sine := sqrt(maxf(0.0, 1.0 - error.w * error.w))

	var axis := Vector3.UP
	if sine > 0.0001:
		axis = Vector3(error.x, error.y, error.z) / sine

	var inv_mass: float = 0.0 if (pelvis.freeze or is_zero_approx(pelvis.mass)) else 1.0 / pelvis.mass
	var inertia: float = inv_mass ** -1.0 * 0.3
	var derivative := 2.0 * sqrt(upright_kp * inertia) * upright_damp

	var torque := axis * angle * upright_kp - pelvis.angular_velocity * derivative

	pelvis.apply_torque(torque.limit_length(6000.0))
