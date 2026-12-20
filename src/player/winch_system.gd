class_name WinchSystem
extends RefCounted
## Owns the two arm winches: attach state, tether length, reel in/out,
## and the damped-spring forces that pull each hand toward its anchor.
## Forces are applied at the hand offset, so the body swings from the
## hand instead of reeling its face into the wall.


class Winch:
	var anchor_local: Vector3
	var rope: MeshInstance3D
	var attached: bool = false
	var point: Vector3 = Vector3.ZERO
	var length: float = 0.0
	var reeling_in: bool = false
	var reeling_out: bool = false

	func _init(local_offset: Vector3, rope_node: MeshInstance3D) -> void:
		anchor_local = local_offset
		rope = rope_node


var winches: Array[Winch] = []

var stiffness: float = 6000.0
var damping_ratio: float = 0.9
var reel_speed: float = 6.0
var minimum_length: float = 0.8
var maximum_length: float = 80.0


func setup(left_offset: Vector3, right_offset: Vector3, left_rope: MeshInstance3D, right_rope: MeshInstance3D) -> void:
	winches = [
		Winch.new(left_offset, left_rope),
		Winch.new(right_offset, right_rope),
	]


func toggle(index: int, aim_ray: RayCast3D, body_transform: Transform3D) -> String:
	var winch: Winch = winches[index]

	if winch.attached:
		winch.attached = false
		return "WINCH %s RELEASED" % side_name(index)

	aim_ray.force_raycast_update()

	if not aim_ray.is_colliding():
		return "NO HIT"

	var collider := aim_ray.get_collider()
	if collider == null or not collider.is_in_group("grabbable"):
		return "NOT GRABBABLE"

	winch.attached = true
	winch.point = aim_ray.get_collision_point()

	var hand := body_transform * winch.anchor_local
	winch.length = clampf(hand.distance_to(winch.point), minimum_length, maximum_length)

	return "WINCH %s LOCKED" % side_name(index)


func apply_forces(state: PhysicsDirectBodyState3D, reel_left: bool, reel_right: bool, reel_out: bool) -> float:
	var basis := state.transform.basis
	var peak_tension := 0.0

	var reel_commands := [reel_left, reel_right]

	for index in winches.size():
		var winch: Winch = winches[index]

		winch.reeling_in = false
		winch.reeling_out = false

		if not winch.attached:
			continue

		if reel_commands[index]:
			if reel_out:
				winch.length = minf(maximum_length, winch.length + reel_speed * state.step)
				winch.reeling_out = true
			else:
				winch.length = maxf(minimum_length, winch.length - reel_speed * state.step)
				winch.reeling_in = true

		var offset := basis * winch.anchor_local
		var hand := state.transform.origin + offset

		var tension := _apply_tether(state, hand, winch.point, winch.length, offset)
		peak_tension = maxf(peak_tension, tension)

	return peak_tension


func update_visuals(body_transform: Transform3D, hand_positions: Array[Vector3]) -> void:
	for index in winches.size():
		var winch: Winch = winches[index]

		if winch.attached:
			Geom.place_segment(winch.rope, hand_positions[index], winch.point)
		else:
			winch.rope.visible = false


func release_all() -> void:
	for winch in winches:
		winch.attached = false


func hud_text() -> String:
	var parts: Array[String] = []

	for index in winches.size():
		var winch: Winch = winches[index]

		if not winch.attached:
			parts.append("%s ○" % side_name(index))
			continue

		var arrow := "●"
		if winch.reeling_in:
			arrow = "▼"
		elif winch.reeling_out:
			arrow = "▲"

		parts.append("%s %s %.1fm" % [side_name(index), arrow, winch.length])

	return "   ".join(parts)


func side_name(index: int) -> String:
	return "L" if index == 0 else "R"


## Damped spring that can only pull. Damping is derived from mass and
## stiffness (c = 2*sqrt(k*m)*zeta) so tuning stiffness never re-breaks feel.
func _apply_tether(state: PhysicsDirectBodyState3D, from: Vector3, to: Vector3, rest_length: float, offset: Vector3) -> float:
	var delta := to - from
	var distance := delta.length()

	if distance <= rest_length or distance < 0.0001:
		return 0.0

	var direction := delta / distance

	var body_mass := 1.0 / state.inverse_mass
	var point_velocity := state.linear_velocity + state.angular_velocity.cross(offset)
	var damping := 2.0 * sqrt(stiffness * body_mass) * damping_ratio

	var force := stiffness * (distance - rest_length) - damping * point_velocity.dot(direction)
	force = clampf(force, 0.0, 60000.0)

	state.apply_force(direction * force, offset)

	return force