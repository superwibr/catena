extends RigidBody3D
class_name Player
## Orchestrator: owns the systems, routes input, drives the camera,
## applies forces in _integrate_forces, poses visuals in _physics_process.

# --- Tuning -------------------------------------------------------------

@export_group("Winches")
@export var winch_stiffness: float = 6000.0
@export var winch_damping_ratio: float = 0.9
@export var reel_speed: float = 6.0
@export var minimum_tether: float = 0.8
@export var maximum_tether: float = 80.0

@export_group("Feet")
@export var foot_stiffness: float = 12000.0
@export var roll_force: float = 700.0
@export var brake_damping: float = 900.0
@export var spread_stiffness: float = 2500.0

@export_group("Balance")
@export var balance_strength: float = 900.0
@export var balance_damping_ratio: float = 0.9
@export var clipped_balance_multiplier: float = 3.0

@export_group("Air control")
@export var sway_force: float = 260.0
@export var hop_speed: float = 4.5

@export_group("Look")
@export var mouse_sensitivity: float = 0.0022
@export var pitch_limit: float = 1.5

# --- Constants ----------------------------------------------------------

const FOOT_LEFT_LOCAL := Vector3(-0.16, -0.9, 0.0)
const FOOT_RIGHT_LOCAL := Vector3(0.16, -0.9, 0.0)

# --- Systems ------------------------------------------------------------

var winches := WinchSystem.new()
var feet := FeetSystem.new()
var balance := BalanceSystem.new()
var limbs := LimbRig.new()

# --- State --------------------------------------------------------------

var yaw: float = 0.0
var pitch: float = 0.0
var spawn_position: Vector3 = Vector3.ZERO
var last_tension: float = 0.0
var notice: String = ""
var notice_time: float = 0.0

# --- Node references ----------------------------------------------------

@onready var gimbal: Node3D = $Gimbal
@onready var camera: Camera3D = $Gimbal/Camera3D
@onready var aim_ray: RayCast3D = $Gimbal/Camera3D/AimRay


func _ready() -> void:
	# Camera decouples from body rotation so swinging never rolls the view.
	gimbal.top_level = true
	gimbal.global_position = global_position + Vector3.UP * 0.62
	camera.make_current()
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED

	# Wire tuning into the systems.
	winches.stiffness = winch_stiffness
	winches.damping_ratio = winch_damping_ratio
	winches.reel_speed = reel_speed
	winches.minimum_length = minimum_tether
	winches.maximum_length = maximum_tether
	winches.setup(
		$ShoulderL.position, $ShoulderR.position,
		$RopeL, $RopeR
	)

	feet.setup(FOOT_LEFT_LOCAL, FOOT_RIGHT_LOCAL)
	feet.foot_stiffness = foot_stiffness
	feet.roll_force = roll_force
	feet.brake_damping = brake_damping
	feet.spread_stiffness = spread_stiffness

	balance.strength = balance_strength
	balance.damping_ratio = balance_damping_ratio
	balance.clipped_multiplier = clipped_balance_multiplier

	limbs.setup(
		[$ShoulderL/ArmL, $ShoulderR/ArmR],
		[$HipL/LegL, $HipR/LegR],
		[$ShoulderL, $ShoulderR],
		[$HipL, $HipR]
	)


# --- Input --------------------------------------------------------------

func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("ui_cancel"):
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE
		return

	if event is InputEventMouseButton and event.pressed:
		if Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
			Input.mouse_mode = Input.MOUSE_MODE_CAPTURED
			return

	if Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
		return

	if event is InputEventMouseMotion:
		yaw -= event.relative.x * mouse_sensitivity
		pitch = clampf(pitch - event.relative.y * mouse_sensitivity, -pitch_limit, pitch_limit)
		return

	var feet_focus := Input.is_action_pressed("feet_focus")

	if event.is_action_pressed("fire_left"):
		if feet_focus:
			_notify(feet.toggle_foot(0, aim_ray))
		else:
			_notify(winches.toggle(0, aim_ray, global_transform))

	elif event.is_action_pressed("fire_right"):
		if feet_focus:
			_notify(feet.toggle_foot(1, aim_ray))
		else:
			_notify(winches.toggle(1, aim_ray, global_transform))

	elif event.is_action_pressed("interact"):
		if not feet.is_riding():
			_hop()

	elif event.is_action_pressed("reset"):
		respawn()


# --- Physics ------------------------------------------------------------

func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	last_tension = 0.0

	var reel_out := Input.is_action_pressed("reel_out_modifier")
	var reel_left := Input.is_action_pressed("reel_left")
	var reel_right := Input.is_action_pressed("reel_right")

	last_tension = maxf(last_tension,
		winches.apply_forces(state, reel_left, reel_right, reel_out))

	var roll_input := Input.get_axis("move_left", "move_right")
	var brake_held := Input.is_action_pressed("interact") and feet.is_riding()
	var hop_pressed := false  # hop handled on input press for pitons

	last_tension = maxf(last_tension,
		feet.apply_forces(state, roll_input, brake_held, hop_pressed))

	# Tuck follows the C key.
	var tuck_target := 1.0 if Input.is_action_pressed("tuck") else 0.0
	feet.tuck = move_toward(feet.tuck, tuck_target, state.step * 5.0)

	# Air sway (also lets you pump a swing while on a piton).
	if not feet.is_riding():
		_apply_sway(state)

	var anchor := feet.anchor_point(state.transform.origin)
	balance.apply(state, gimbal.global_basis, yaw, feet.any_attached(), anchor)


func _apply_sway(state: PhysicsDirectBodyState3D) -> void:
	var sway := Input.get_vector("move_left", "move_right", "move_forward", "move_back")
	if sway == Vector2.ZERO:
		return

	var forward := -gimbal.global_basis.z
	forward.y = 0.0

	var right := gimbal.global_basis.x
	right.y = 0.0

	if forward.length() < 0.001 or right.length() < 0.001:
		return

	var force := right.normalized() * sway.x - forward.normalized() * sway.y
	state.apply_central_force(force * sway_force)


func _hop() -> void:
	if not feet.any_attached():
		_notify("FEET NOT CLIPPED")
		return

	feet.release_all()

	var forward := -gimbal.global_basis.z
	forward.y = 0.0
	if forward.length() > 0.001:
		forward = forward.normalized()

	apply_central_impulse((Vector3.UP * hop_speed + forward * 1.5) * mass)
	_notify("HOP")


# --- Visuals ------------------------------------------------------------

func _physics_process(delta: float) -> void:
	gimbal.global_position = global_position + Vector3.UP * 0.62
	gimbal.global_basis = Basis.from_euler(Vector3(pitch, yaw, 0.0), EULER_ORDER_YXZ)

	limbs.pose(global_transform, winches, feet)
	winches.update_visuals(global_transform, limbs.hand_positions())

	if notice_time > 0.0:
		notice_time -= delta


# --- Helpers ------------------------------------------------------------

func respawn() -> void:
	global_position = spawn_position
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO

	winches.release_all()
	feet.release_all()

	_notify("RESET")


func feet_focus_active() -> bool:
	return Input.is_action_pressed("feet_focus")


func _notify(message: String) -> void:
	notice = message
	notice_time = 2.0


func get_hud_text() -> String:
	var feet_line := feet.hud_text()
	var text := "%s\n%s\nv %.1f m/s   tension %.1f kN" % [
		winches.hud_text(),
		feet_line,
		linear_velocity.length(),
		last_tension / 1000.0,
	]

	if notice_time > 0.0:
		text += "\n» " + notice

	return text