class_name IK
## Tiny two-bone solver shared by arms and legs.
## Given a root, a target, and two bone lengths, it returns the elbow/knee
## position. The "pole" vector hints which way the joint should bend.


static func solve_elbow(
		root: Vector3,
		target: Vector3,
		upper_length: float,
		lower_length: float,
		pole: Vector3) -> Vector3:

	var to_target := target - root
	var distance := to_target.length()

	# Clamp reach so the triangle stays solvable (never fully straight/locked).
	distance = clampf(distance, 0.001, upper_length + lower_length - 0.001)

	var direction := to_target.normalized()

	# Law of cosines: how far along the root->target line the elbow sits.
	var along := (upper_length * upper_length - lower_length * lower_length + distance * distance) / (2.0 * distance)
	var height_squared := maxf(0.0, upper_length * upper_length - along * along)
	var height := sqrt(height_squared)

	# Bend direction = pole projected onto the plane perpendicular to the limb.
	var bend := pole - root
	bend = bend - direction * bend.dot(direction)

	if bend.length() < 0.001:
		bend = direction.cross(Vector3.UP)
		if bend.length() < 0.001:
			bend = direction.cross(Vector3.RIGHT)

	bend = bend.normalized()

	return root + direction * along + bend * height


static func clamped_target(root: Vector3, target: Vector3, max_reach: float) -> Vector3:
	var to_target := target - root
	var distance := to_target.length()

	if distance <= max_reach:
		return target

	return root + to_target.normalized() * max_reach