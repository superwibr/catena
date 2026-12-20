class_name Cable
extends Node3D
## A pre-tensioned elastic span that supports MANY load points.
## It is math + visuals, not a simulated rope: loads register each physics
## step, tension is computed from total stretch, and the cable renders as a
## polyline through the sorted load points. Its collision exists only so the
## aim raycast can hit it; the player's body never collides with it.

@export var anchor_a: Vector3 = Vector3.ZERO
@export var anchor_b: Vector3 = Vector3.ZERO

@export var stiffness: float = 2600.0
@export var damping_ratio: float = 0.7
@export var pre_tension: float = 0.97
@export var radius: float = 0.035

const MAX_SEGMENTS := 8
const RELAX_SPEED := 12.0
const RELAX_EPSILON := 0.02

var world_a: Vector3 = Vector3.ZERO
var world_b: Vector3 = Vector3.ZERO
var rest_length: float = 0.0

var _segment_meshes: Array[MeshInstance3D] = []
var _segment_shapes: Array[CollisionShape3D] = []
var _segment_boxes: Array[BoxShape3D] = []

var _display_points: PackedVector3Array = PackedVector3Array()
var _display_params: PackedFloat32Array = PackedFloat32Array()
var _loaded_this_step: bool = false
var _last_tension: float = 0.0


func _ready() -> void:
	add_to_group("cable")

	world_a = global_transform * anchor_a
	world_b = global_transform * anchor_b
	rest_length = world_a.distance_to(world_b) * pre_tension

	_display_points = PackedVector3Array([world_a, world_b])
	_display_params = PackedFloat32Array([0.0, 1.0])

	var cable_material := StandardMaterial3D.new()
	cable_material.albedo_color = Color(0.2, 0.95, 1.0)
	cable_material.emission_enabled = true
	cable_material.emission = Color(0.2, 0.95, 1.0)
	cable_material.emission_energy_multiplier = 2.0

	var segment_mesh := CylinderMesh.new()
	segment_mesh.top_radius = radius
	segment_mesh.bottom_radius = radius
	segment_mesh.height = 1.0
	segment_mesh.radial_segments = 8

	var collision_body := StaticBody3D.new()
	collision_body.name = "CollisionBody"
	collision_body.collision_layer = 4
	collision_body.collision_mask = 0
	collision_body.add_to_group("grabbable")
	collision_body.add_to_group("cable_body")
	add_child(collision_body)

	for index in MAX_SEGMENTS:
		var mesh_instance := MeshInstance3D.new()
		mesh_instance.mesh = segment_mesh
		mesh_instance.material_override = cable_material
		add_child(mesh_instance)
		_segment_meshes.append(mesh_instance)

		var box := BoxShape3D.new()
		var shape := CollisionShape3D.new()
		shape.shape = box
		collision_body.add_child(shape)
		_segment_boxes.append(box)
		_segment_shapes.append(shape)

	_build_anchor_marker(world_a)
	_build_anchor_marker(world_b)

	_render()


## Called by FeetSystem during _integrate_forces. Each load is a dictionary
## with "point" (world position) and "offset" (body-local force offset).
func solve(state: PhysicsDirectBodyState3D, loads: Array[Dictionary]) -> float:
	if loads.is_empty():
		return 0.0

	var entries: Array = []
	for load in loads:
		entries.append({
			"point": load.point,
			"offset": load.offset,
			"t": _parameter_along(load.point),
		})

	entries.sort_custom(func(left, right): return left.t < right.t)

	if entries.size() > MAX_SEGMENTS - 1:
		entries.resize(MAX_SEGMENTS - 1)

	var points := PackedVector3Array([world_a])
	var params := PackedFloat32Array([0.0])

	for entry in entries:
		points.append(entry.point)
		params.append(entry.t)

	points.append(world_b)
	params.append(1.0)

	var total_length := 0.0
	for index in range(points.size() - 1):
		total_length += points[index].distance_to(points[index + 1])

	var stretch := total_length - rest_length

	var body_mass := 1.0 / state.inverse_mass
	var damping := 2.0 * sqrt(stiffness * body_mass) * damping_ratio

	var length_rate := 0.0
	for index in entries.size():
		var point := points[index + 1]
		var to_previous := (points[index] - point).normalized()
		var to_next := (points[index + 2] - point).normalized()

		var bisector := to_previous + to_next
		if bisector.length() > 0.001:
			bisector = bisector.normalized()

		var point_velocity := state.linear_velocity + state.angular_velocity.cross(entries[index].offset)
		length_rate += point_velocity.dot(bisector)

	length_rate /= float(entries.size())

	var tension := clampf(stiffness * stretch - damping * length_rate, 0.0, 90000.0)

	for index in entries.size():
		var point := points[index + 1]
		var to_previous := (points[index] - point).normalized()
		var to_next := (points[index + 2] - point).normalized()

		state.apply_force((to_previous + to_next) * tension, entries[index].offset)

	_display_points = points
	_display_params = params
	_loaded_this_step = true
	_last_tension = tension

	return tension


func closest_point(point: Vector3) -> Dictionary:
	var span := world_b - world_a
	var t := clampf((point - world_a).dot(span) / span.length_squared(), 0.0, 1.0)
	var projected := world_a + span * t

	return {"point": projected, "t": t, "dist": point.distance_to(projected)}


func tangent() -> Vector3:
	return (world_b - world_a).normalized()


func _physics_process(delta: float) -> void:
	if not _loaded_this_step and _display_points.size() > 2:
		var max_deviation := 0.0

		for index in range(1, _display_points.size() - 1):
			var straight := world_a.lerp(world_b, _display_params[index])
			_display_points[index] = _display_points[index].lerp(straight, 1.0 - exp(-RELAX_SPEED * delta))
			max_deviation = maxf(max_deviation, _display_points[index].distance_to(straight))

		if max_deviation < RELAX_EPSILON:
			_display_points = PackedVector3Array([world_a, world_b])
			_display_params = PackedFloat32Array([0.0, 1.0])

	_loaded_this_step = false
	_render()


func _parameter_along(point: Vector3) -> float:
	var span := world_b - world_a
	return clampf((point - world_a).dot(span) / span.length_squared(), 0.0, 1.0)


func _render() -> void:
	var segment_count := _display_points.size() - 1

	for index in MAX_SEGMENTS:
		if index < segment_count:
			var point_a := _display_points[index]
			var point_b := _display_points[index + 1]

			Geom.place_segment(_segment_meshes[index], point_a, point_b)
			_place_collision(_segment_shapes[index], _segment_boxes[index], point_a, point_b)
		else:
			_segment_meshes[index].visible = false
			_segment_shapes[index].disabled = true


func _place_collision(shape: CollisionShape3D, box: BoxShape3D, point_a: Vector3, point_b: Vector3) -> void:
	var length := point_a.distance_to(point_b)

	if length < 0.01:
		shape.disabled = true
		return

	shape.disabled = false
	box.size = Vector3(radius * 2.2, length, radius * 2.2)
	shape.global_transform = Transform3D(Geom.segment_rotation(point_a, point_b), (point_a + point_b) * 0.5)


func _build_anchor_marker(position: Vector3) -> void:
	var material := StandardMaterial3D.new()
	material.albedo_color = Color(1.0, 0.7, 0.28)
	material.emission_enabled = true
	material.emission = Color(1.0, 0.7, 0.28)
	material.emission_energy_multiplier = 3.0

	var mesh := SphereMesh.new()
	mesh.radius = 0.09
	mesh.height = 0.18

	var marker := MeshInstance3D.new()
	marker.mesh = mesh
	marker.material_override = material
	add_child(marker)
	marker.global_position = position