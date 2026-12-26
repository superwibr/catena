class_name AcrobatRigController
extends Node3D

@export var pelvis: RigidBody3D
@export var left_leg: SpringLegActuator
@export var right_leg: SpringLegActuator
@export var ground_mask: int = 0b10

@export_group("Stance & Step Trigger")
@export var leg_ratio: float = 0.92
@export var stance_half_width: float = 0.15
@export var step_radius: float = 0.24
@export var capture_lead: float = 0.16
@export var arc_duration: float = 0.24
@export var arc_lift: float = 0.13
@export var contact_tolerance: float = 0.14

@export_group("Pelvis Balance Springs")
@export var pelvis_height_kp: float = 280.0
@export var pelvis_height_kd: float = 42.0
@export var torso_kp: float = 110.0
@export var torso_kd: float = 22.0
@export var max_torso_torque: float = 340.0

var move_input: Vector3 = Vector3.ZERO
## Set true on tightropes or climbing holds so external logic owns foot forces/anchors.
var external_foot_control: bool = false

var _anchors: Dictionary = {} # SpringLegActuator -> Vector3
var _arc_timer: Dictionary = {} # SpringLegActuator -> float (0..1, 1 = planted)

func _ready() -> void:
	pelvis.can_sleep = false
	for leg in [left_leg, right_leg]:
		_anchors[leg] = leg.tip_world()
		_arc_timer[leg] = 1.0

func _physics_process(delta: float) -> void:
	var forward: Vector3 = _forward_xz()
	var right: Vector3 = forward.cross(Vector3.UP).normalized() # +X forward, +Y up -> +Z right

	var com_data: Dictionary = _compute_com_state()
	var com: Vector3 = com_data.pos
	var com_vel: Vector3 = com_data.vel
	var total_mass: float = com_data.mass

	var ground_y: float = _ground_y_below(com)
	var legs: Array[SpringLegActuator] = [left_leg, right_leg]
	var grounded_count: int = 0

	for i in legs.size():
		var leg: SpringLegActuator = legs[i]
		var other: SpringLegActuator = legs[1 - i]

		leg.guide_active = not external_foot_control
		leg.desired_length = leg.total_reach * leg_ratio

		if not external_foot_control:
			_update_ground_anchor(delta, leg, other, com, com_vel, forward, right, ground_y)

		var grounded: bool = leg.tip_world().y <= ground_y + contact_tolerance and _arc_timer[leg] >= 0.65
		leg.support_active = grounded
		if grounded:
			grounded_count += 1

	var share_mass: float = total_mass / float(maxi(grounded_count, 1))
	for leg in legs:
		leg.apply_forces(forward, share_mass)

	if grounded_count > 0 and not external_foot_control:
		var target_h: float = maxf(left_leg.total_reach, right_leg.total_reach) * leg_ratio
		var fy: float = (target_h - (pelvis.global_position.y - ground_y)) * pelvis_height_kp - pelvis.linear_velocity.y * pelvis_height_kd
		pelvis.apply_central_force(Vector3(0.0, fy, 0.0).limit_length(total_mass * 24.0))

	_apply_tilt_spring(forward, right)

func _update_ground_anchor(
	delta: float,
	leg: SpringLegActuator,
	other: SpringLegActuator,
	com: Vector3,
	com_vel: Vector3,
	forward: Vector3,
	right: Vector3,
	ground_y: float
) -> void:
	var t: float = minf(1.0, _arc_timer[leg] + delta / maxf(arc_duration, 0.05))
	_arc_timer[leg] = t

	var desired_vel := Vector3(move_input.x, 0.0, move_input.z)
	var capture_xz := Vector3(com.x, 0.0, com.z) + Vector3(com_vel.x, 0.0, com_vel.z) * capture_lead + desired_vel * 0.14
	var ideal_spot: Vector3 = capture_xz + right * (stance_half_width * leg.side_sign)
	ideal_spot.y = ground_y

	var anchor: Vector3 = _anchors[leg]
	var drift: float = Vector2(ideal_spot.x - anchor.x, ideal_spot.z - anchor.z).length()
	var other_planted: bool = _arc_timer[other] >= 0.85

	if t >= 1.0 and other_planted and drift > step_radius:
		_anchors[leg] = ideal_spot
		_arc_timer[leg] = 0.0
		t = 0.0

	var lift: float = sin(t * PI) * arc_lift if t < 1.0 else 0.0
	leg.target_world = _anchors[leg] + Vector3.UP * lift
	leg.foot_marker.global_position = leg.target_world

func _compute_com_state() -> Dictionary:
	var w_pos := Vector3.ZERO
	var w_vel := Vector3.ZERO
	var total_mass := 0.0
	for body in [pelvis, left_leg.thigh_body, left_leg.shin_body, right_leg.thigh_body, right_leg.shin_body]:
		w_pos += body.global_position * body.mass
		w_vel += body.linear_velocity * body.mass
		total_mass += body.mass
	if total_mass <= 0.0:
		return {"pos": pelvis.global_position, "vel": Vector3.ZERO, "mass": 1.0}
	return {"pos": w_pos / total_mass, "vel": w_vel / total_mass, "mass": total_mass}

func _forward_xz() -> Vector3:
	var f: Vector3 = pelvis.global_basis.x
	f.y = 0.0
	return f.normalized() if f.length_squared() > 1e-6 else Vector3.RIGHT

func _ground_y_below(point: Vector3) -> float:
	var origin := Vector3(point.x, point.y + 0.5, point.z)
	var query := PhysicsRayQueryParameters3D.create(origin, origin + Vector3.DOWN * 5.0, ground_mask)
	query.exclude = [
		pelvis.get_rid(),
		left_leg.thigh_body.get_rid(),
		left_leg.shin_body.get_rid(),
		right_leg.thigh_body.get_rid(),
		right_leg.shin_body.get_rid(),
	]
	var hit: Dictionary = get_world_3d().direct_space_state.intersect_ray(query)
	return hit["position"].y if not hit.is_empty() else point.y - left_leg.total_reach

func _apply_tilt_spring(_forward: Vector3, right: Vector3) -> void:
	var desired_up: Vector3 = Vector3.UP.rotated(right, -move_input.length() * 0.05).normalized()
	var q_tilt := Quaternion(pelvis.global_basis.y.normalized(), desired_up)
	if q_tilt.w < 0.0:
		q_tilt = -q_tilt

	var angle: float = q_tilt.get_angle()
	var axis := Vector3.UP
	if angle > 0.0001:
		var s: float = sqrt(maxf(0.0, 1.0 - q_tilt.w * q_tilt.w))
		if s > 0.0001:
			axis = Vector3(q_tilt.x, q_tilt.y, q_tilt.z) / s

	var ang_vel: Vector3 = pelvis.angular_velocity
	var yaw_vel: Vector3 = Vector3.UP * ang_vel.dot(Vector3.UP)
	var tilt_vel: Vector3 = ang_vel - yaw_vel

	# Critically damped angular acceleration (omega_n = 14 rad/s, zeta = 1.0),
	# then mapped through pelvis's actual world-space inertia so kd*dt/I << 1.
	var omega: float = 14.0
	var tilt_accel: Vector3 = axis * angle * (omega * omega) - tilt_vel * (2.0 * omega)
	var yaw_accel: Vector3 = -yaw_vel * 12.0
	var desired_accel: Vector3 = tilt_accel + yaw_accel

	var inv_inertia: Basis = pelvis.get_inverse_inertia_tensor()
	var tau: Vector3 = inv_inertia.inverse() * desired_accel
	pelvis.apply_torque(tau.limit_length(max_torso_torque))

