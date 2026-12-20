class_name FeetSystem
extends RefCounted
## Owns the two feet. Each foot is independently FREE, clipped to a PITON,
## or riding a CABLE. Riding feet register as load points on their cable;
## a soft spread spring pushes the feet apart along the cable (wider at
## speed) so you ride stable instead of whipping on a single point.


enum FootMode { FREE, PITON, CABLE }


class Foot:
	var local_offset: Vector3
	var mode: FootMode = FootMode.FREE
	var piton: Piton = null
	var cable: Cable = null

	func _init(offset: Vector3) -> void:
		local_offset = offset


var feet: Array[Foot] = []

var foot_stiffness: float = 12000.0
var roll_force: float = 700.0
var brake_damping: float = 900.0
var spread_stiffness: float = 2500.0
var base_spread: float = 0.4
var spread_speed_factor: float = 0.07
var maximum_spread: float = 1.7

var tuck: float = 0.0
var current_spread: float = 0.4
var braking: bool = false


func setup(left_offset: Vector3, right_offset: Vector3) -> void:
	feet = [Foot.new(left_offset), Foot.new(right_offset)]


## Alt+click: clip this foot to whatever the crosshair hits, or unclip.
func toggle_foot(index: int, aim_ray: RayCast3D) -> String:
	var foot: Foot = feet[index]

	if foot.mode != FootMode.FREE:
		foot.mode = FootMode.FREE
		foot.piton = null
		foot.cable = null
		return "FOOT %s FREE" % side_name(index)

	aim_ray.force_raycast_update()

	if not aim_ray.is_colliding():
		return "NO FOOT TARGET"

	var collider := aim_ray.get_collider()

	if collider is Piton:
		foot.mode = FootMode.PITON
		foot.piton = collider
		return "FOOT %s CLIPPED — PITON" % side_name(index)

	if collider != null and collider.is_in_group("cable_body"):
		var cable := collider.get_parent() as Cable
		if cable:
			foot.mode = FootMode.CABLE
			foot.cable = cable
			return "FOOT %s ON CABLE" % side_name(index)

	return "NOT A FOOT TARGET"


func apply_forces(state: PhysicsDirectBodyState3D, roll_input: float, brake_held: bool, hop_pressed: bool) -> float:
	var basis := state.transform.basis
	var peak_tension := 0.0

	braking = false

	if hop_pressed and _any_piton():
		release_all()
		return 0.0

	# Piton feet: strong short tethers pull each foot to its clip point.
	for foot in feet:
		if foot.mode == FootMode.PITON and is_instance_valid(foot.piton):
			var offset := basis * foot.local_offset
			var foot_position := state.transform.origin + offset
			peak_tension = maxf(peak_tension,
				_apply_piton_tether(state, foot_position, foot.piton.clip_point(), offset))

	# Cable feet: group by cable so both feet on one cable become two loads.
	var loads_by_cable: Dictionary = {}

	for foot in feet:
		if foot.mode == FootMode.CABLE and is_instance_valid(foot.cable):
			if not loads_by_cable.has(foot.cable):
				loads_by_cable[foot.cable] = []
			loads_by_cable[foot.cable].append(foot)

	for cable in loads_by_cable:
		var riding_feet: Array = loads_by_cable[cable]
		var loads: Array[Dictionary] = []

		for foot in riding_feet:
			var offset: Vector3 = basis * foot.local_offset
			loads.append({
				"point": state.transform.origin + offset,
				"offset": offset,
			})

		peak_tension = maxf(peak_tension, cable.solve(state, loads))

		var tangent: Variant = cable.tangent()
		var tangent_speed := state.linear_velocity.dot(tangent)

		if roll_input != 0.0:
			for foot in riding_feet:
				state.apply_force(tangent * roll_input * roll_force, basis * foot.local_offset)

		if brake_held:
			braking = true
			for foot in riding_feet:
				var offset: Vector3 = basis * foot.local_offset
				state.apply_force(-tangent * tangent_speed * brake_damping, offset)

		current_spread = clampf(base_spread + absf(tangent_speed) * spread_speed_factor, base_spread, maximum_spread)

		if riding_feet.size() == 2:
			_apply_spread_spring(state, basis, riding_feet, tangent)

	return peak_tension


func _apply_spread_spring(state: PhysicsDirectBodyState3D, basis: Basis, riding_feet: Array, tangent: Vector3) -> void:
	var left_foot: Foot = riding_feet[0]
	var right_foot: Foot = riding_feet[1]

	var left_position := state.transform.origin + basis * left_foot.local_offset
	var right_position := state.transform.origin + basis * right_foot.local_offset

	var separation := (right_position - left_position).dot(tangent)
	var error := current_spread - separation

	var force := tangent * error * spread_stiffness

	state.apply_force(force, basis * right_foot.local_offset)
	state.apply_force(-force, basis * left_foot.local_offset)


## Anchor used by the balance system: average of all attached foot anchors.
func anchor_point(body_position: Vector3) -> Dictionary:
	var sum := Vector3.ZERO
	var count := 0

	for foot in feet:
		if foot.mode == FootMode.PITON and is_instance_valid(foot.piton):
			sum += foot.piton.clip_point()
			count += 1
		elif foot.mode == FootMode.CABLE and is_instance_valid(foot.cable):
			var foot_position := body_position + foot.local_offset
			sum += foot.cable.closest_point(foot_position).point
			count += 1

	if count == 0:
		return {"has_anchor": false, "point": Vector3.ZERO}

	return {"has_anchor": true, "point": sum / float(count)}


## World-space foot targets for the leg IK.
func foot_targets(body_transform: Transform3D) -> Array[Vector3]:
	var targets: Array[Vector3] = []
	var basis := body_transform.basis

	for index in feet.size():
		var foot: Foot = feet[index]
		var side := -1.0 if index == 0 else 1.0

		match foot.mode:
			FootMode.PITON:
				var clip := foot.piton.clip_point() if is_instance_valid(foot.piton) else body_transform.origin
				targets.append(clip + basis.x * side * 0.08)

			FootMode.CABLE:
				targets.append(body_transform * foot.local_offset)

			FootMode.FREE:
				var dangle := Vector3(side * 0.12, -0.9 + tuck * 0.55, 0.05 - tuck * 0.35)
				targets.append(body_transform * dangle)

	return targets


func release_all() -> void:
	for foot in feet:
		foot.mode = FootMode.FREE
		foot.piton = null
		foot.cable = null


func any_attached() -> bool:
	for foot in feet:
		if foot.mode != FootMode.FREE:
			return true
	return false


func is_riding() -> bool:
	for foot in feet:
		if foot.mode == FootMode.CABLE:
			return true
	return false


func _any_piton() -> bool:
	for foot in feet:
		if foot.mode == FootMode.PITON:
			return true
	return false


func hud_text() -> String:
	var parts: Array[String] = []

	for index in feet.size():
		var foot: Foot = feet[index]
		var label := "FREE"

		match foot.mode:
			FootMode.PITON: label = "PITON"
			FootMode.CABLE: label = "CABLE"

		parts.append("%s:%s" % [side_name(index), label])

	var extra := ""
	if braking:
		extra = "  BRAKE"

	return "FEET  %s   spread %.2fm%s" % [" / ".join(parts), current_spread, extra]


func side_name(index: int) -> String:
	return "L" if index == 0 else "R"


func _apply_piton_tether(state: PhysicsDirectBodyState3D, from: Vector3, to: Vector3, offset: Vector3) -> float:
	var delta := to - from
	var distance := delta.length()

	if distance < 0.0001:
		return 0.0

	var direction := delta / distance

	var body_mass := 1.0 / state.inverse_mass
	var point_velocity := state.linear_velocity + state.angular_velocity.cross(offset)
	var damping := 2.0 * sqrt(foot_stiffness * body_mass)

	var force := foot_stiffness * distance - damping * point_velocity.dot(direction)
	force = clampf(force, 0.0, 90000.0)

	state.apply_force(direction * force, offset)

	return force