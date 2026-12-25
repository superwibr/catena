class_name JointMotorDriver
extends Joint3D

enum Mode { ACTIVE, DAMP_ONLY, RAGDOLL }

@export var rig_controller: AcrobatRigController
@export var mode: Mode = Mode.ACTIVE
@export var kp: float = 16.0
@export var max_speed: float = 14.0
@export var force_limit: float = 650.0
@export var axis_sign: Vector3 = Vector3(-1.0, -1.0, -1.0)

var body_a: RigidBody3D
var body_b: RigidBody3D
var desired_rel_basis: Basis = Basis.IDENTITY
var _is_hinge: bool = false
var _active_kp: float = 16.0
var _active_force_limit: float = 650.0

func _ready() -> void:
	body_a = get_node_or_null(node_a) as RigidBody3D
	body_b = get_node_or_null(node_b) as RigidBody3D

	var node: Joint3D = self
	_is_hinge = node is HingeJoint3D

	_active_kp = kp
	_active_force_limit = force_limit

	if body_a:
		body_a.can_sleep = false
	if body_b:
		body_b.can_sleep = false

	_apply_mode_settings()

func set_mode(new_mode: Mode) -> void:
	if mode == new_mode:
		return
	mode = new_mode
	_apply_mode_settings()

func set_motor_profile(new_kp: float, new_force_limit: float) -> void:
	_active_kp = new_kp
	if is_equal_approx(_active_force_limit, new_force_limit):
		return
	_active_force_limit = new_force_limit
	if mode == Mode.RAGDOLL:
		return
	if _is_hinge:
		set("motor/max_impulse", _active_force_limit)
	else:
		for axis in ["x", "y", "z"]:
			set("angular_motor_%s/force_limit" % axis, _active_force_limit)

func set_desired_world_basis(desired_b_world: Basis) -> void:
	if body_a == null:
		return
	desired_rel_basis = body_a.global_basis.inverse() * desired_b_world

func _apply_mode_settings() -> void:
	var motor_on: bool = mode != Mode.RAGDOLL
	if _is_hinge:
		set("motor/enable", motor_on)
		set("motor/max_impulse", _active_force_limit)
	else:
		for axis in ["x", "y", "z"]:
			set("angular_motor_%s/enabled" % axis, motor_on)
			set("angular_motor_%s/force_limit" % axis, _active_force_limit)

func _physics_process(_delta: float) -> void:
	if body_a == null or body_b == null or mode == Mode.RAGDOLL:
		return

	if mode == Mode.DAMP_ONLY:
		_write_motor_velocity(Vector3.ZERO)
		return

	var current_rel: Basis = body_a.global_basis.inverse() * body_b.global_basis
	var q_err: Quaternion = (
		desired_rel_basis.get_rotation_quaternion()
		* current_rel.get_rotation_quaternion().inverse()
	).normalized()
	if q_err.w < 0.0:
		q_err = -q_err

	var angle: float = q_err.get_angle()
	var err_vec: Vector3 = Vector3.ZERO if angle < 0.0001 else q_err.get_axis() * angle
	_write_motor_velocity(err_vec * _active_kp)

func _write_motor_velocity(raw_vel: Vector3) -> void:
	if _is_hinge:
		# HingeJoint3D drives around its local Z axis.
		var v: float = clampf(raw_vel.z * axis_sign.z, -max_speed, max_speed)
		set("motor/target_velocity", v)
	else:
		set("angular_motor_x/target_velocity", clampf(raw_vel.x * axis_sign.x, -max_speed, max_speed))
		set("angular_motor_y/target_velocity", clampf(raw_vel.y * axis_sign.y, -max_speed, max_speed))
		set("angular_motor_z/target_velocity", clampf(raw_vel.z * axis_sign.z, -max_speed, max_speed))
