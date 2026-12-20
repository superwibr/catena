class_name BalanceSystem
extends RefCounted
## The reaction-wheel core. A PD orientation controller:
##  - Free / swinging: pulls you upright toward world-up, facing camera yaw.
##  - Feet clipped:    pulls your head AWAY from the anchor, so you hang
##                     naturally (even upside down). Releasing the feet
##                     returns you to upright — that is your righting move.


var strength: float = 900.0
var damping_ratio: float = 0.9
var clipped_multiplier: float = 3.0


func apply(state: PhysicsDirectBodyState3D, camera_basis: Basis, yaw: float, feet_attached: bool, anchor: Dictionary) -> void:
	var desired_up := Vector3.UP

	if feet_attached and anchor.has_anchor:
		var away: Vector3 = state.transform.origin - anchor.point
		if away.length() > 0.001:
			desired_up = away.normalized()

	# Rotate world-up toward the desired up, then apply camera yaw.
	var tilt := Quaternion(Vector3.UP, desired_up)
	var desired_basis := Basis(tilt) * Basis(Vector3.UP, yaw)

	var error := desired_basis.get_rotation_quaternion() * state.transform.basis.get_rotation_quaternion().inverse()

	if error.w < 0.0:
		error = Quaternion(-error.x, -error.y, -error.z, -error.w)

	var angle := 2.0 * acos(clampf(error.w, -1.0, 1.0))
	var sine := sqrt(maxf(0.0, 1.0 - error.w * error.w))

	var axis := Vector3.UP
	if sine > 0.0001:
		axis = Vector3(error.x, error.y, error.z) / sine

	var proportional := strength
	if feet_attached:
		proportional *= clipped_multiplier

	var inertia := state.inverse_mass ** -1.0 * 0.3
	var derivative := 2.0 * sqrt(proportional * inertia) * damping_ratio

	var torque := axis * angle * proportional - state.angular_velocity * derivative

	state.apply_torque(torque.limit_length(6000.0))