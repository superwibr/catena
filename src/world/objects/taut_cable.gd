class_name TautCable
extends Node3D

## Massless elastic cable strung between two fixed anchors, supporting
## dynamic loads (rigid bodies attached at a local offset).
##
## Model:
##     force_on_load_j = (tension + k_bend_effective) * (u_{j+1} - u_j)
##
## where:
##     u_i              = unit direction of segment i
##     tension          = tension_stiffness * max(0, total_length - rest_length)
##     k_bend_effective = bend_stiffness  +  anti_z_term
##     anti_z_term > 0  only when neighbouring bends are opposed (Z-shape)
##
## Properties that fall out of this model:
##   * Uniform tension: a massless cable has no friction to make tension
##     vary along its length, so one scalar T serves every load.
##   * Trampoline: T grows with total extension (cubic in deflection for
##     small d), giving the soft-then-firm feel of a taut string.
##   * Anti-Z: pure bending resistance is linear in kink angle, so small
##     rotations cost little; the anti-Z term detects the Z configuration
##     (adjacent bends pointing in opposite directions) and adds a large
##     restoring stiffness there without affecting V-shapes.
##   * Sliding is free: no material state, no arc-length integration.
##     The chain is rebuilt from body positions each tick.
##   * Momentum preserved on grab/release: the cable holds only references
##     to rigid bodies, never modifies their velocity.

# ----------------------------------------------------------------------
#  Tuning
# ----------------------------------------------------------------------

@export_group("Geometry")
## Rest length of the cable. This is the length it tries to return to;
## a winch changes this value to reel in or let out.
@export var rest_length: float = 5.0

@export_group("Stiffness")
## Newton per metre of total extension. Controls trampoline bounce.
@export var tension_stiffness: float = 2000.0

## Newton per radian of kink at a load. Resists every bend, including
## infinitesimal ones — the term that fixes the wrestling / Z problem
## at small deflections.
@export var bend_stiffness: float = 400.0

## Additional Newton per radian applied only when adjacent bends at a
## load are opposed (Z-shape). This is what actually prevents the player
## from twisting the cable with their feet.
@export var anti_z_stiffness: float = 2000.0

@export_group("Servo (CONTROLLED loads)")
## N per metre of arc-position error.
@export var servo_stiffness: float = 500.0
## N per m/s of arc velocity.
@export var servo_damping: float = 50.0
## Safety clamp for the servo force, N.
@export var servo_max_force: float = 5000.0

# ----------------------------------------------------------------------
#  Public types
# ----------------------------------------------------------------------

## How a load moves along the cable.
enum SlideMode {
	## The load slides wherever physics takes it (foot clip on a zipline).
	FREE,
	## The load's arc position is driven externally via `target_arc`
	## (winch pulling the player, motorised pulley).
	CONTROLLED,
}

## Returned by `add_load`. Keep the reference; it stays valid even as the
## internal chain order changes.
class Load:
	var body: RigidBody3D
	var offset: Vector3            ## body-local offset of the attachment point
	var mode: SlideMode
	var arc: float = 0.0           ## current arc position (m from anchor A)
	var target_arc: float = -1.0   ## CONTROLLED setpoint; -1 = unset

	## World position of the attachment point.
	func world_position() -> Vector3:
		return body.global_position + body.global_transform.basis * offset

# ----------------------------------------------------------------------
#  State
# ----------------------------------------------------------------------

var _anchor_a: Node3D
var _anchor_b: Node3D
var _loads: Array[Load] = []
var _next_id: int = 0

# ----------------------------------------------------------------------
#  Signals
# ----------------------------------------------------------------------

signal load_attached(load: Load)
signal load_released(load: Load)

# ----------------------------------------------------------------------
# Registration & querying
# ----------------------------------------------------------------------

func _ready() -> void:
	add_to_group("taut_cables")

static func find_all(tree: SceneTree) -> Array:
	return tree.get_nodes_in_group("taut_cables")

# ----------------------------------------------------------------------
#  Public API
# ----------------------------------------------------------------------

## Configure the cable with its two anchors. `length` overrides the initial
## rest length; if omitted, the current straight-line distance is used.
func setup(anchor_a: Node3D, anchor_b: Node3D, length: float = -1.0) -> void:
	_anchor_a = anchor_a
	_anchor_b = anchor_b
	if length > 0.0:
		rest_length = length
	elif anchor_a and anchor_b:
		rest_length = anchor_a.global_position.distance_to(anchor_b.global_position)

## Winch control. Shortening pulls loads toward anchor A; lengthening lets
## them sag.
func set_rest_length(length: float) -> void:
	rest_length = length

## Attach a rigid body. `offset` is the attachment point in the body's
## local space. Returns a Load handle; store it for later `remove_load`.
func add_load(body: RigidBody3D, offset: Vector3 = Vector3.ZERO,
		mode: SlideMode = SlideMode.FREE) -> Load:
	var load := Load.new()
	load.body = body
	load.offset = offset
	load.mode = mode
	# _next_id acts as a stable tiebreaker when two loads project to the
	# same point on the anchor axis.
	load.set_meta("_id", _next_id)
	_next_id += 1
	_loads.append(load)
	_sort_loads_by_position()
	load_attached.emit(load)
	return load

## Detach a previously attached load. The rigid body keeps all its
## momentum; only the cable's forces stop.
func remove_load(load: Load) -> void:
	if _loads.has(load):
		_loads.erase(load)
		load_released.emit(load)

## Number of loads currently carried by the cable.
func get_load_count() -> int:
	return _loads.size()

## Total extension beyond rest length, in metres. Zero means slack.
func get_extension() -> float:
	if not _anchor_a or not _anchor_b:
		return 0.0
	var points := _build_chain_points()
	var total := 0.0
	for i in points.size() - 1:
		total += points[i].distance_to(points[i + 1])
	return max(0.0, total - rest_length)

## Is the cable currently taut (carrying any tension)?
func is_taut() -> bool:
	return get_extension() > 0.001

# ----------------------------------------------------------------------
#  Physics
# ----------------------------------------------------------------------

func _physics_process(delta: float) -> void:
	if not _anchor_a or not _anchor_b or _loads.is_empty():
		return

	_sort_loads_by_position()

	# Build the piecewise-linear chain: anchor_a → load_0 → ... → anchor_b.
	var points := _build_chain_points()
	var segment_count := points.size() - 1

	# Segment unit directions and lengths.
	var dirs: Array[Vector3] = []
	var seg_lens: Array[float] = []
	var total_length := 0.0
	for i in segment_count:
		var d := points[i + 1] - points[i]
		var L := d.length()
		seg_lens.append(L)
		dirs.append(d / max(L, 1e-6))
		total_length += L

	# Update each load's arc position (metres from anchor A).
	var cumulative := 0.0
	for i in segment_count - 1:
		cumulative += seg_lens[i]
		if i < _loads.size():
			var load := _loads[i]
			load.set_meta("_prev_arc", load.arc)
			load.arc = cumulative

	# Uniform tension from total extension.
	var tension: float = tension_stiffness * max(0.0, total_length - rest_length)

	# Bend vector at each load: b_j = u_{j+1} - u_j. This is the vector
	# from the incoming segment direction to the outgoing one; its
	# magnitude is the kink angle (for small bends) and its direction is
	# the straightening direction.
	var bends: Array[Vector3] = []
	var bend_hats: Array[Vector3] = []
	for j in _loads.size():
		var b := dirs[j + 1] - dirs[j]
		bends.append(b)
		bend_hats.append(b / max(b.length(), 1e-6))

	# Apply forces.
	for j in _loads.size():
		var load := _loads[j]
		if not is_instance_valid(load.body):
			continue

		# Effective bending stiffness = base + anti-Z, where anti-Z
		# only fires when a neighbour's bend is opposed to this one.
		var k_bend := bend_stiffness
		if j > 0:
			var alignment := -bend_hats[j].dot(bend_hats[j - 1])
			if alignment > 0.0:
				k_bend += anti_z_stiffness * alignment
		if j + 1 < _loads.size():
			var alignment := -bend_hats[j].dot(bend_hats[j + 1])
			if alignment > 0.0:
				k_bend += anti_z_stiffness * alignment

		var force := (tension + k_bend) * bends[j]

		if load.mode == SlideMode.CONTROLLED:
			force += _compute_servo_force(load, j, dirs, delta)

		# Apply the force at the attachment point (in body-local space).
		var attach_local := load.body.global_transform.basis * load.offset
		load.body.apply_force(force, attach_local)

# ----------------------------------------------------------------------
#  Internal helpers
# ----------------------------------------------------------------------

func _build_chain_points() -> Array[Vector3]:
	var points: Array[Vector3] = [_anchor_a.global_position]
	for load in _loads:
		points.append(load.world_position())
	points.append(_anchor_b.global_position)
	return points

func _compute_servo_force(load: Load, index: int,
		dirs: Array[Vector3], delta: float) -> Vector3:
	# First frame in CONTROLLED mode: lock the setpoint to current arc so
	# the load doesn't jerk toward the anchor.
	if load.target_arc < 0.0:
		load.target_arc = load.arc
		return Vector3.ZERO

	var error := load.target_arc - load.arc
	var prev_arc: float = load.get_meta("_prev_arc", load.arc)
	var arc_velocity: float = (load.arc - prev_arc) / max(delta, 1e-6)

	# Tangent along the cable at this load: average of adjacent segments.
	var tangent := (dirs[index] + dirs[index + 1]).normalized()

	var servo: Vector3 = (servo_stiffness * error - servo_damping * arc_velocity) * tangent
	return servo.limit_length(servo_max_force)

## Keep `_loads` ordered along the cable so the chain is topologically
## correct. Sorted by projection onto the anchor-to-anchor axis, with a
## creation-order tiebreaker for stability.
func _sort_loads_by_position() -> void:
	if _loads.size() <= 1 or not _anchor_a or not _anchor_b:
		return
	var axis := _anchor_b.global_position - _anchor_a.global_position
	if axis.length_squared() < 1e-6:
		return

	# Fast path: already in order (the common case).
	for i in range(_loads.size() - 1):
		var a := (_loads[i].world_position() - _anchor_a.global_position).dot(axis)
		var b := (_loads[i + 1].world_position() - _anchor_a.global_position).dot(axis)
		if a > b:
			_loads.sort_custom(func(x: Load, y: Load) -> bool:
				var xp := (x.world_position() - _anchor_a.global_position).dot(axis)
				var yp := (y.world_position() - _anchor_a.global_position).dot(axis)
				if abs(xp - yp) < 0.001:
					return x.get_meta("_id") < y.get_meta("_id")
				return xp < yp
			)
			return

# ----------------------------------------------------------------------
#  Proximity queries
# ----------------------------------------------------------------------

## Closest point on the cable to `query_pos`.
## Returns {} if the cable has no geometry yet.
## Otherwise: {distance, point, arc, segment_index, t}
##   distance      = metres from query_pos to the closest point
##   point         = world-space closest point
##   arc           = arc length from anchor A to that point
##   segment_index = which segment (0 .. n-1)
##   t             = local parameter along that segment in [0, 1]
func closest_point_to(query_pos: Vector3) -> Dictionary:
	return _closest_on_polyline(_build_chain_points(), query_pos)

## Ray-cast against the cable.
## Returns {} if the ray misses, else: {point, distance, arc, segment_index, t}
## `distance` is the distance along the ray to the closest hit.
## `thickness` gives the cable a gameplay radius (a pure 1D polyline has
## zero probability of being hit by a ray).
func raycast(ray_origin: Vector3, ray_direction: Vector3,
		max_distance: float = 1000.0, thickness: float = 0.05) -> Dictionary:
	return _raycast_polyline(_build_chain_points(), ray_origin, ray_direction,
			max_distance, thickness)

## Ray-cast against *every* cable in the scene. Returns the closest hit,
## or {}. The returned dict also contains a `cable` key pointing at the
## TautCable that was hit.
static func raycast_any(tree: SceneTree, ray_origin: Vector3,
		ray_direction: Vector3, max_distance: float = 1000.0,
		thickness: float = 0.05) -> Dictionary:
	var best := {}
	var best_dist := max_distance
	for cable in find_all(tree):
		var hit: Dictionary = cable.raycast(ray_origin, ray_direction,
				best_dist, thickness)
		if not hit.is_empty() and hit.distance < best_dist:
			best_dist = hit.distance
			best = hit
			best["cable"] = cable
	return best

## Ray-cast against every cable in the scene, returning all hits sorted
## by distance. Each entry has a `cable` key.
static func raycast_all(tree: SceneTree, ray_origin: Vector3,
		ray_direction: Vector3, max_distance: float = 1000.0,
		thickness: float = 0.05) -> Array:
	var hits: Array = []
	for cable in find_all(tree):
		var hit: Dictionary = cable.raycast(ray_origin, ray_direction,
				max_distance, thickness)
		if not hit.is_empty():
			hit["cable"] = cable
			hits.append(hit)
	hits.sort_custom(func(a, b): return a.distance < b.distance)
	return hits

# ----------------------------------------------------------------------
#  Internal geometry helpers (static so they can be reused)
# ----------------------------------------------------------------------

static func _closest_on_polyline(points: Array[Vector3], query: Vector3) -> Dictionary:
	if points.size() < 2:
		return {}
	var best := {"distance": INF, "point": Vector3.ZERO,
			"arc": 0.0, "segment_index": -1, "t": 0.0}
	var arc := 0.0
	for i in points.size() - 1:
		var a := points[i]
		var b := points[i + 1]
		var ab := b - a
		var ab_len_sq := ab.length_squared()
		var ab_len := sqrt(ab_len_sq)
		var t := 0.0
		if ab_len_sq > 1e-9:
			t = clamp((query - a).dot(ab) / ab_len_sq, 0.0, 1.0)
		var p := a + ab * t
		var d := query.distance_to(p)
		if d < best.distance:
			best = {
				"distance": d,
				"point": p,
				"arc": arc + ab_len * t,
				"segment_index": i,
				"t": t,
			}
		arc += ab_len
	return best

static func _raycast_polyline(points: Array[Vector3], ray_origin: Vector3,
		ray_direction: Vector3, max_distance: float,
		thickness: float) -> Dictionary:
	if points.size() < 2:
		return {}
	var dir_n := ray_direction.normalized()
	var best := {}
	var best_t := max_distance
	var arc := 0.0
	for i in points.size() - 1:
		var a := points[i]
		var b := points[i + 1]
		var u := b - a
		var u_len := u.length()
		if u_len < 1e-6:
			continue
		var u_n := u / u_len

		# Closest approach between the infinite ray and the segment.
		# Ray:     P(t) = ray_origin + t * dir_n,  t >= 0
		# Segment: Q(s) = a + s * u_n,             s in [0, u_len]
		# Minimising |P(t) - Q(s)|^2 gives a 2x2 linear system whose
		# determinant is 1 - (dir_n·u_n)^2.  When the ray is parallel
		# to the segment the determinant vanishes; project the ray
		# origin onto the segment instead.
		var w0 := ray_origin - a
		var B := dir_n.dot(u_n)
		var D := w0.dot(dir_n)
		var E := w0.dot(u_n)
		var denom := 1.0 - B * B
		var t: float
		var s: float
		if abs(denom) < 1e-6:
			t = 0.0
			s = clamp(E, 0.0, u_len)
		else:
			t = (E * B - D) / denom
			s = (E - B * D) / denom
			# Clamp the segment parameter; if it goes out of range the
			# closest point on the segment is an endpoint, and the ray
			# parameter must be recomputed accordingly.
			if t < 0.0:
				t = 0.0
				s = clamp(E, 0.0, u_len)
			elif s < 0.0:
				s = 0.0
				t = max(0.0, -D)
			elif s > u_len:
				s = u_len
				t = max(0.0, u_len * B - D)

		if t > best_t:
			arc += u_len
			continue

		var ray_p := ray_origin + dir_n * t
		var seg_p := a + u_n * s
		if ray_p.distance_to(seg_p) <= thickness:
			best_t = t
			best = {
				"point": seg_p,
				"distance": t,
				"arc": arc + s,
				"segment_index": i,
				"t": t,
			}
		arc += u_len
	return best