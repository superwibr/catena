class_name AcrobatRigController
extends Node3D

@export var pelvis: RigidBody3D
@export var left_leg: PegLegIK
@export var right_leg: PegLegIK
@export var simbicon: SimbiconController
@export var ground_mask: int = 0b10

@export_group("Torso PD")
@export var torso_kp: float = 120.0
@export var torso_kd: float = 24.0
@export var max_torso_torque: float = 400.0

@export_group("Knee poles")
@export var stance_pole_forward: float = 0.35
@export var swing_pole_forward: float = 0.55
@export var pole_drop: float = 0.10

## World-space XZ desired movement direction. Set by input.
var move_input: Vector3 = Vector3.ZERO

var override_mode: JointMotorDriver.Mode = JointMotorDriver.Mode.ACTIVE

var _all_joints: Array[JointMotorDriver] = []
var _previous_com: Vector3 = Vector3.ZERO
var _has_previous_com: bool = false
var _simbicon_initialized: bool = false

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

	var com: Vector3 = _compute_com()
	var com_velocity: Vector3 = Vector3.ZERO
	if _has_previous_com and delta > 0.0001:
		com_velocity = (com - _previous_com) / delta
	_previous_com = com
	_has_previous_com = true

	var ground_y: float = _ground_y_below(com)

	simbicon.desired_velocity = Vector3(move_input.x, 0.0, move_input.z)

	if not _simbicon_initialized:
		simbicon.reset(left_leg.tip_world(), right_leg.tip_world(), ground_y)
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

	var swing_leg: PegLegIK = right_leg if command.swing_is_right else left_leg
	var stance_leg: PegLegIK = left_leg if command.swing_is_right else right_leg

	# SIMBICON's stance foot is locked. Do not recompute it every frame.
	stance_leg.foot_target.global_position = command.stance_foot

	# Swing foot follows the FSM trajectory and COM feedback.
	swing_leg.foot_target.global_position = command.swing_target

	# Knee poles. The pole is what breaks the IK plane; it is not a physical
	# object. Keep the stance pole ahead of the knee and the swing pole
	# slightly higher as the leg lifts.
	_place_pole(stance_leg, forward, stance_pole_forward, pole_drop)
	_place_pole(
		swing_leg,
		forward,
		lerpf(stance_pole_forward, swing_pole_forward, command.swing_t),
		pole_drop - 0.08 * command.swing_t
	)

	# Retarget virtual skeleton targets to physical limb bases.
	left_leg.solve_to_target()
	right_leg.solve_to_target()

	# SIMBICON torso control: world-frame PD on the pelvis.
	_apply_torso_pd(command.torso_pitch, command.torso_roll, forward, right)

# ----------------------------------------------------------------------
#  Bases and COM
# ----------------------------------------------------------------------

func _forward_xz() -> Vector3:
	var f: Vector3 = pelvis.global_basis.x
	f.y = 0.0
	if f.length_squared() < 1e-6:
		return Vector3.RIGHT
	return f.normalized()

func _compute_com() -> Vector3:
	var weighted: Vector3 = Vector3.ZERO
	var total_mass: float = 0.0

	for body in [
		pelvis,
		left_leg.thigh_body,
		left_leg.shin_body,
		right_leg.thigh_body,
		right_leg.shin_body,
	]:
		weighted += body.global_position * body.mass
		total_mass += body.mass

	if total_mass <= 0.0:
		return pelvis.global_position
	return weighted / total_mass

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
	desired_up = desired_up.rotated(right, pitch)
	desired_up = desired_up.rotated(forward, roll)

	var desired_right: Vector3 = forward.cross(desired_up).normalized()
	desired_up = desired_right.cross(forward).normalized()

	# Acrobat uses +X as forward, so the basis columns are
	# X = forward, Y = up, Z = right.
	var desired_basis := Basis(forward, desired_up, desired_right)

	var current_q: Quaternion = pelvis.global_basis.get_rotation_quaternion()
	var desired_q: Quaternion = desired_basis.get_rotation_quaternion()

	var error_q: Quaternion = (desired_q * current_q.inverse()).normalized()
	if error_q.w < 0.0:
		error_q = -error_q

	var angle: float = 2.0 * acos(clampf(error_q.w, -1.0, 1.0))

	var axis: Vector3 = Vector3.UP
	if angle > 0.0001:
		var sine: float = sqrt(maxf(0.0, 1.0 - error_q.w * error_q.w))
		if sine > 0.0001:
			axis = Vector3(error_q.x, error_q.y, error_q.z) / sine

	var torque: Vector3 = axis * angle * torso_kp
	torque -= pelvis.angular_velocity * torso_kd

	pelvis.apply_torque(torque.limit_length(max_torso_torque))

func _place_pole(leg: PegLegIK, forward: Vector3, forward_amount: float, drop: float) -> void:
	leg.knee_pole.global_position = (
		leg.hip_world()
		+ forward * forward_amount
		+ Vector3.DOWN * drop
	)