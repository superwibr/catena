extends RigidBody3D
class_name Player
## Hybrid controller: a free-rotating rigidbody driven by constraint forces
## inside _integrate_forces, plus a PD "gyro" torque that keeps you upright.

@export_group("Winches")
@export var winch_stiffness: float = 6000.0   # N per meter of stretch
@export var winch_damping_ratio: float = 0.9  # 1.0 = critically damped, no bounce
@export var winch_speed: float = 6.0          # m/s reel-in while SHIFT held
@export var min_tether: float = 0.8           # keeps your head out of the wall
@export var max_tether: float = 80.0

@export_group("Feet")
@export var foot_stiffness: float = 12000.0
@export var clip_range_piton: float = 1.8
@export var clip_range_cable: float = 1.4
@export var roll_force: float = 700.0         # N along the cable when rolling
@export var hop_speed: float = 4.5            # m/s added by SPACE

@export_group("Gyro balance")
@export var balance_strength: float = 900.0
@export var balance_damping_ratio: float = 0.9
@export var clipped_balance_mult: float = 3.0 # stand solid on a piton

@export_group("Air control")
@export var sway_force: float = 260.0

@export_group("Look")
@export var mouse_sensitivity: float = 0.0022
@export var pitch_limit: float = 1.35

const FOOT_LOCAL := Vector3(0.0, -0.85, 0.0)

enum FeetMode { FREE, PITON, CABLE }

class Winch:
	var anchor_local: Vector3
	var rope: MeshInstance3D
	var attached: bool = false
	var point: Vector3 = Vector3.ZERO
	var length: float = 0.0
	func _init(local: Vector3, rope_node: MeshInstance3D) -> void:
		anchor_local = local
		rope = rope_node

var winches := []
var feet_mode: FeetMode = FeetMode.FREE
var piton_target: Piton = null
var cable_target: Cable = null

var yaw: float = 0.0
var pitch: float = 0.0
var spawn_position: Vector3 = Vector3.ZERO
var last_tension: float = 0.0
var notice: String = ""
var notice_time: float = 0.0

@onready var gimbal: Node3D = $Gimbal
@onready var camera: Camera3D = $Gimbal/Camera3D
@onready var aim_ray: RayCast3D = $Gimbal/Camera3D/AimRay

func _ready() -> void:
	# Camera decouples from body rotation: no roll sickness while swinging.
	gimbal.top_level = true
	gimbal.global_position = global_position + Vector3.UP * 0.62
	camera.make_current()
	Input.mouse_mode = Input.MOUSE_MODE_CAPTURED
	winches = [
		Winch.new($ArmL.position, $RopeL),
		Winch.new($ArmR.position, $RopeR),
	]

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
	elif event.is_action_pressed("fire_left"):
		_toggle_winch(0)
	elif event.is_action_pressed("fire_right"):
		_toggle_winch(1)
	elif event.is_action_pressed("clip_feet"):
		_toggle_feet()
	elif event.is_action_pressed("jump"):
		_hop()
	elif event.is_action_pressed("reset"):
		respawn()

func _physics_process(delta: float) -> void:
	gimbal.global_position = global_position + Vector3.UP * 0.62
	gimbal.global_basis = Basis.from_euler(Vector3(pitch, yaw, 0.0), EULER_ORDER_YXZ)
	for w in winches:
		if w.attached:
			Geom.place_segment(w.rope, global_transform * w.anchor_local, w.point)
		else:
			w.rope.visible = false
	if notice_time > 0.0:
		notice_time -= delta

# ---------------------------------------------------------------- forces

func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	var dt := state.step
	var basis := state.transform.basis
	last_tension = 0.0

	if Input.is_action_pressed("winch"):
		for w in winches:
			if w.attached:
				w.length = maxf(min_tether, w.length - winch_speed * dt)

	for w in winches:
		if not w.attached:
			continue
		var offset: Vector3 = basis * w.anchor_local
		var hand: Vector3 = state.transform.origin + offset
		last_tension = maxf(last_tension,
			_apply_tether(state, hand, w.point, w.length, winch_stiffness, winch_damping_ratio, offset))

	var foot_offset := basis * FOOT_LOCAL
	var foot := state.transform.origin + foot_offset
	match feet_mode:
		FeetMode.PITON:
			if is_instance_valid(piton_target):
				last_tension = maxf(last_tension,
					_apply_tether(state, foot, piton_target.clip_point(), 0.02, foot_stiffness, 1.0, foot_offset))
		FeetMode.CABLE:
			if is_instance_valid(cable_target):
				last_tension = maxf(last_tension,
					cable_target.apply_load(state, foot, foot_offset, mass))
				var roll := Input.get_axis("move_left", "move_right")
				if roll != 0.0:
					var dir := cable_target.tangent()
					if dir.dot(gimbal.global_basis.x) < 0.0:
						dir = -dir
					state.apply_force(dir * roll * roll_force, foot_offset)

	# Gentle air sway; on a piton it lets you pump a swing.
	if feet_mode != FeetMode.CABLE:
		var sway := Input.get_vector("move_left", "move_right", "move_forward", "move_back")
		if sway != Vector2.ZERO:
			var fwd := -gimbal.global_basis.z
			fwd.y = 0.0
			var right := gimbal.global_basis.x
			right.y = 0.0
			if fwd.length() > 0.001 and right.length() > 0.001:
				state.apply_central_force((right.normalized() * sway.x - fwd.normalized() * sway.y) * sway_force)

	_apply_balance(state)

## Damped spring that can only pull. Damping is derived from mass and
## stiffness (c = 2*sqrt(k*m)*zeta) so tuning k never re-breaks the feel.
func _apply_tether(state: PhysicsDirectBodyState3D, from: Vector3, to: Vector3,
		rest: float, k: float, zeta: float, offset: Vector3) -> float:
	var d := to - from
	var dist := d.length()
	if dist <= rest or dist < 0.0001:
		return 0.0
	var dir := d / dist
	var point_vel := state.linear_velocity + state.angular_velocity.cross(offset)
	var c := 2.0 * sqrt(k * mass) * zeta
	var f := k * (dist - rest) - c * point_vel.dot(dir)
	f = clampf(f, 0.0, 60000.0)
	state.apply_force(dir * f, offset)
	return f

## PD orientation controller = the reaction-wheel core. Torque toward
## upright-facing-camera-yaw, minus angular velocity damping.
func _apply_balance(state: PhysicsDirectBodyState3D) -> void:
	var desired := Basis(Vector3.UP, yaw)
	var q_err := desired.get_rotation_quaternion() * state.transform.basis.get_rotation_quaternion().inverse()
	if q_err.w < 0.0:
		q_err = Quaternion(-q_err.x, -q_err.y, -q_err.z, -q_err.w)
	var angle := 2.0 * acos(clampf(q_err.w, -1.0, 1.0))
	var s := sqrt(maxf(0.0, 1.0 - q_err.w * q_err.w))
	var axis := Vector3.UP
	if s > 0.0001:
		axis = Vector3(q_err.x, q_err.y, q_err.z) / s
	var kp := balance_strength
	if feet_mode == FeetMode.PITON:
		kp *= clipped_balance_mult
	var inertia := mass * 0.3
	var kd := 2.0 * sqrt(kp * inertia) * balance_damping_ratio
	var torque := axis * angle * kp - state.angular_velocity * kd
	state.apply_torque(torque.limit_length(6000.0))

# ---------------------------------------------------------------- actions

func _toggle_winch(i: int) -> void:
	var w: Winch = winches[i]
	if w.attached:
		w.attached = false
		_notify("WINCH %s RELEASED" % ["L", "R"][i])
		return
	aim_ray.force_raycast_update()
	if not aim_ray.is_colliding():
		_notify("NO HIT")
		return
	var collider := aim_ray.get_collider()
	if collider == null or not collider.is_in_group("grabbable"):
		_notify("NOT GRABBABLE")
		return
	w.attached = true
	w.point = aim_ray.get_collision_point()
	var hand := global_transform * w.anchor_local
	w.length = clampf(hand.distance_to(w.point), min_tether, max_tether)
	_notify("WINCH %s LOCKED" % ["L", "R"][i])

func _toggle_feet() -> void:
	if feet_mode != FeetMode.FREE:
		feet_mode = FeetMode.FREE
		piton_target = null
		cable_target = null
		_notify("FEET FREE")
		return
	var foot := global_transform * FOOT_LOCAL
	var best_piton: Piton = null
	var best_d := clip_range_piton
	for p in get_tree().get_nodes_in_group("piton"):
		var d := foot.distance_to(p.global_position)
		if d < best_d:
			best_d = d
			best_piton = p
	if best_piton:
		feet_mode = FeetMode.PITON
		piton_target = best_piton
		_notify("FEET CLIPPED — PITON")
		return
	var best_cable: Cable = null
	var best_cd := clip_range_cable
	for c in get_tree().get_nodes_in_group("cable"):
		var info: Dictionary = c.closest_point(foot)
		if info.dist < best_cd:
			best_cd = info.dist
			best_cable = c
	if best_cable:
		feet_mode = FeetMode.CABLE
		cable_target = best_cable
		_notify("FEET ON CABLE — A/D TO ROLL")
		return
	_notify("NO ANCHOR IN RANGE")

func _hop() -> void:
	if feet_mode == FeetMode.FREE:
		_notify("FEET NOT CLIPPED")
		return
	feet_mode = FeetMode.FREE
	piton_target = null
	cable_target = null
	var fwd := -gimbal.global_basis.z
	fwd.y = 0.0
	if fwd.length() > 0.001:
		fwd = fwd.normalized()
	apply_central_impulse((Vector3.UP * hop_speed + fwd * 1.5) * mass)
	_notify("HOP")

func respawn() -> void:
	global_position = spawn_position
	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	for w in winches:
		w.attached = false
	feet_mode = FeetMode.FREE
	piton_target = null
	cable_target = null
	_notify("RESET")

func _notify(msg: String) -> void:
	notice = msg
	notice_time = 2.0

func get_hud_text() -> String:
	var l := "L ● %.1fm" % winches[0].length if winches[0].attached else "L ○"
	var r := "R ● %.1fm" % winches[1].length if winches[1].attached else "R ○"
	var feet := "FREE"
	match feet_mode:
		FeetMode.PITON: feet = "CLIPPED · PITON"
		FeetMode.CABLE: feet = "ROLLING · CABLE"
	var txt := "%s   %s\nFEET  %s\nv %.1f m/s   tension %.1f kN" % [l, r, feet, linear_velocity.length(), last_tension / 1000.0]
	if notice_time > 0.0:
		txt += "\n» " + notice
	return txt