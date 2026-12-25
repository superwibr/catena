class_name SimbiconController
extends Node

enum State { STAND, LEFT_SWING, LEFT_LAND, RIGHT_SWING, RIGHT_LAND }

@export_group("Timing")
@export var swing_time: float = 0.30
@export var land_time: float = 0.06
@export var step_height: float = 0.12
@export var max_step: float = 0.45
@export var base_step: float = 0.0
@export var stance_width: float = 0.15
@export var min_lateral_sep: float = 0.14
@export var max_lateral_sep: float = 0.55

@export_group("Standing")
@export var stand_move_threshold: float = 0.1
@export var stand_step_threshold: float = 0.20
@export var stand_settle_speed: float = 0.25
@export var stand_capture_time: float = 0.14

@export_group("Foot placement feedback")
## Sagittal: forward/back COM offset and velocity.
@export var c_d_sag: float = 0.55
@export var c_v_sag: float = 0.18
## Coronal: left/right COM offset and velocity.
@export var c_d_lat: float = 0.65
@export var c_v_lat: float = 0.22

@export_group("Torso")
@export var torso_pitch: float = 0.1
@export var torso_roll: float = 0.0
@export var lean_per_speed: float = 0.03

var state: State = State.STAND
var state_time: float = 0.0
var left_anchor: Vector3 = Vector3.ZERO
var right_anchor: Vector3 = Vector3.ZERO
var stance_foot: Vector3 = Vector3.ZERO
var swing_start: Vector3 = Vector3.ZERO
var swing_goal: Vector3 = Vector3.ZERO
var swing_is_right: bool = true
var initialized: bool = false

## Set by the player controller. XZ world velocity.
var desired_velocity: Vector3 = Vector3.ZERO

func reset(
	left_foot: Vector3,
	right_foot: Vector3,
	ground_y: float,
	com: Vector3 = Vector3.ZERO,
	forward: Vector3 = Vector3.RIGHT,
	right: Vector3 = Vector3.BACK
) -> void:
	initialized = true
	state = State.STAND
	state_time = 0.0
	swing_is_right = true
	if com != Vector3.ZERO:
		var base := Vector3(com.x, ground_y, com.z)
		left_anchor = base - right * stance_width
		right_anchor = base + right * stance_width
	else:
		left_anchor = Vector3(left_foot.x, ground_y, left_foot.z)
		right_anchor = Vector3(right_foot.x, ground_y, right_foot.z)
	stance_foot = left_anchor
	swing_start = right_anchor
	swing_goal = right_anchor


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
	var speed: float = Vector2(desired_velocity.x, desired_velocity.z).length()

	if state == State.STAND:
		var mid: Vector3 = (left_anchor + right_anchor) * 0.5
		var horiz_vel := Vector3(com_velocity.x, 0.0, com_velocity.z)
		var capture_offset := Vector3(com.x - mid.x, 0.0, com.z - mid.z) + horiz_vel * stand_capture_time

		if speed >= stand_move_threshold or capture_offset.length() > stand_step_threshold:
			# Swing the foot on the side the body is drifting toward to catch the fall.
			swing_is_right = capture_offset.dot(right) >= 0.0
			stance_foot = left_anchor if swing_is_right else right_anchor
			swing_start = right_foot if swing_is_right else left_foot
			_compute_swing_goal(com, com_velocity, forward, right, ground_y)
			state = State.RIGHT_SWING if swing_is_right else State.LEFT_SWING
			state_time = 0.0
		else:
			return {
				"is_standing": true,
				"swing_is_right": false,
				"left_target": left_anchor,
				"right_target": right_anchor,
				"stance_foot": left_anchor,
				"swing_target": right_anchor,
				"swing_t": 0.0,
				"torso_pitch": torso_pitch,
				"torso_roll": torso_roll,
			}

	var swing_actual: Vector3 = right_foot if swing_is_right else left_foot

	if state == State.RIGHT_SWING or state == State.LEFT_SWING:
		_compute_swing_goal(com, com_velocity, forward, right, ground_y)
		if state_time >= swing_time:
			state = State.RIGHT_LAND if swing_is_right else State.LEFT_LAND
			state_time = 0.0
	else:
		if state_time >= land_time:
			_finish_land(swing_actual, com_velocity, ground_y, speed)
			if state == State.STAND:
				return {
					"is_standing": true,
					"swing_is_right": false,
					"left_target": left_anchor,
					"right_target": right_anchor,
					"stance_foot": left_anchor,
					"swing_target": right_anchor,
					"swing_t": 0.0,
					"torso_pitch": torso_pitch,
					"torso_roll": torso_roll,
				}

	var t: float = 1.0
	if state == State.RIGHT_SWING or state == State.LEFT_SWING:
		t = clampf(state_time / swing_time, 0.0, 1.0)

	var smooth_t: float = t * t * (3.0 - 2.0 * t)
	var xz: Vector3 = swing_start.lerp(swing_goal, smooth_t)
	var lift: float = sin(t * PI) * step_height
	var swing_target := Vector3(xz.x, ground_y + lift, xz.z)

	var left_target: Vector3 = stance_foot if swing_is_right else swing_target
	var right_target: Vector3 = swing_target if swing_is_right else stance_foot

	return {
		"is_standing": false,
		"swing_is_right": swing_is_right,
		"left_target": left_target,
		"right_target": right_target,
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

	var target_v_sag: float = desired_velocity.dot(forward)
	var feed_forward: float = target_v_sag * swing_time
	var sagittal: float = clampf(
		base_step + feed_forward + c_d_sag * d_sag + c_v_sag * (v_sag - target_v_sag),
		-max_step,
		max_step
	)


	var side: float = 1.0 if swing_is_right else -1.0
	var raw_lat: float = 2.0 * stance_width * side + c_d_lat * d_lat + c_v_lat * v_lat
	var lateral: float = clampf(raw_lat * side, min_lateral_sep, max_lateral_sep) * side

	swing_goal = Vector3(stance_foot.x, ground_y, stance_foot.z)
	swing_goal += forward * sagittal
	swing_goal += right * lateral

func _finish_land(swing_actual: Vector3, com_velocity: Vector3, ground_y: float, speed: float) -> void:
	var landed := Vector3(swing_actual.x, ground_y, swing_actual.z)
	if swing_is_right:
		left_anchor = stance_foot
		right_anchor = landed
	else:
		right_anchor = stance_foot
		left_anchor = landed

	var horiz_speed: float = Vector2(com_velocity.x, com_velocity.z).length()
	if speed < stand_move_threshold and horiz_speed < stand_settle_speed:
		state = State.STAND
		state_time = 0.0
		return

	var old_stance: Vector3 = stance_foot
	stance_foot = landed
	swing_start = old_stance

	swing_is_right = not swing_is_right
	state = State.RIGHT_SWING if swing_is_right else State.LEFT_SWING
	state_time = 0.0
