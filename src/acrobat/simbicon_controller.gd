class_name SimbiconController
extends Node

enum State { LEFT_SWING, LEFT_LAND, RIGHT_SWING, RIGHT_LAND }

@export_group("Timing")
@export var swing_time: float = 0.30
@export var land_time: float = 0.06
@export var step_height: float = 0.12
@export var max_step: float = 0.55
@export var base_step: float = 0.0
@export var stance_width: float = 0.15

@export_group("Foot placement feedback")
## Sagittal: forward/back COM offset and velocity.
@export var c_d_sag: float = 0.55
@export var c_v_sag: float = 0.18
## Coronal: left/right COM offset and velocity.
@export var c_d_lat: float = 0.65
@export var c_v_lat: float = 0.22

@export_group("Torso")
@export var torso_pitch: float = 0.0
@export var torso_roll: float = 0.0
@export var lean_per_speed: float = 0.03

var state: State = State.RIGHT_SWING
var state_time: float = 0.0
var stance_foot: Vector3 = Vector3.ZERO
var swing_start: Vector3 = Vector3.ZERO
var swing_goal: Vector3 = Vector3.ZERO
var swing_is_right: bool = true
var initialized: bool = false

## Set by the player controller. XZ world velocity.
var desired_velocity: Vector3 = Vector3.ZERO

func reset(left_foot: Vector3, right_foot: Vector3, ground_y: float) -> void:
	initialized = true
	state = State.RIGHT_SWING
	state_time = 0.0
	swing_is_right = true
	stance_foot = Vector3(left_foot.x, ground_y, left_foot.z)
	swing_start = right_foot
	swing_goal = Vector3(right_foot.x, ground_y, right_foot.z)

func update(
	delta: float,
	com: Vector3,
	com_velocity: Vector3,
	forward: Vector3,
	right: Vector3,
	ground_y: float,
	left_foot: Vector3,
	right_foot: Vector3
) -> Dictionary:
	if not initialized:
		reset(left_foot, right_foot, ground_y)

	state_time += delta
	var swing_actual: Vector3 = right_foot if swing_is_right else left_foot

	if state == State.RIGHT_SWING or state == State.LEFT_SWING:
		_compute_swing_goal(com, com_velocity, forward, right, ground_y)
		if state_time >= swing_time:
			state = State.RIGHT_LAND if swing_is_right else State.LEFT_LAND
			state_time = 0.0
	else:
		if state_time >= land_time:
			_finish_land(swing_actual, ground_y)

	var t: float = 1.0
	if state == State.RIGHT_SWING or state == State.LEFT_SWING:
		t = clampf(state_time / swing_time, 0.0, 1.0)

	var smooth_t: float = t * t * (3.0 - 2.0 * t)
	var xz: Vector3 = swing_start.lerp(swing_goal, smooth_t)
	var lift: float = sin(t * PI) * step_height
	var swing_target := Vector3(xz.x, ground_y + lift, xz.z)

	var speed: float = desired_velocity.length()

	return {
		"swing_is_right": swing_is_right,
		"stance_foot": stance_foot,
		"swing_target": swing_target,
		"swing_t": t,
		"torso_pitch": torso_pitch + speed * lean_per_speed,
		"torso_roll": torso_roll,
	}

func _compute_swing_goal(
	com: Vector3,
	com_velocity: Vector3,
	forward: Vector3,
	right: Vector3,
	ground_y: float
) -> void:
	var d_sag: float = (com - stance_foot).dot(forward)
	var v_sag: float = com_velocity.dot(forward)
	var d_lat: float = (com - stance_foot).dot(right)
	var v_lat: float = com_velocity.dot(right)

	# Desired speed feed-forward. If you command 0.5 m/s, the foot should
	# land roughly half a step ahead of the stance foot.
	var feed_forward: float = desired_velocity.dot(forward) * swing_time

	# SIMBICON balance feedback, expressed as a foot position offset.
	# For small angles this is equivalent to theta_d = theta_d0 + c_d*d + c_v*v,
	# but it is easier to apply directly to a foot target than to a joint angle.
	var sagittal: float = base_step + feed_forward + c_d_sag * d_sag + c_v_sag * v_sag
	sagittal = clampf(sagittal, -max_step, max_step)

	var side: float = 1.0 if swing_is_right else -1.0
	var raw_lat: float = 2.0 * stance_width * side + c_d_lat * d_lat + c_v_lat * v_lat
	var lateral: float = clampf(raw_lat * side, 0.14, 0.55) * side

	swing_goal = Vector3(stance_foot.x, ground_y, stance_foot.z)
	swing_goal += forward * sagittal
	swing_goal += right * lateral

func _finish_land(swing_actual: Vector3, ground_y: float) -> void:
	var old_stance: Vector3 = stance_foot

	# The foot that just landed becomes the new stance foot. Use its actual
	# position, not the target, so physical foot lag does not accumulate.
	stance_foot = Vector3(swing_actual.x, ground_y, swing_actual.z)
	swing_start = old_stance

	swing_is_right = not swing_is_right
	state = State.RIGHT_SWING if swing_is_right else State.LEFT_SWING
	state_time = 0.0