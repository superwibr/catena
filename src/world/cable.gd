class_name Cable
extends Node3D
## A pre-tensioned elastic span. Pure math + visuals: it applies tension to
## whatever loads it and draws two straight segments around the load point.
## Its collision exists only so the aim raycast can hit it; the player's
## body never collides with it (see layer masks).

@export var stiffness: float = 2600.0
@export var damping_ratio: float = 0.7
@export var pre_tension: float = 0.97  # rest length = span * this; <1 keeps it taut
@export var radius: float = 0.035

var anchor_a: Vector3 = Vector3.ZERO
var anchor_b: Vector3 = Vector3.ZERO
var rest_length: float = 0.0
var loaded: bool = false
var load_point: Vector3 = Vector3.ZERO

var _vertex: Vector3 = Vector3.ZERO
var _seg_a: MeshInstance3D
var _seg_b: MeshInstance3D
var _shape_a: CollisionShape3D
var _shape_b: CollisionShape3D
var _box_a := BoxShape3D.new()
var _box_b := BoxShape3D.new()

func setup(a: Vector3, b: Vector3) -> void:
	anchor_a = a
	anchor_b = b
	rest_length = a.distance_to(b) * pre_tension
	_vertex = (a + b) * 0.5

func _ready() -> void:
	add_to_group("cable")
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.2, 0.95, 1.0)
	mat.emission_enabled = true
	mat.emission = Color(0.2, 0.95, 1.0)
	mat.emission_energy_multiplier = 2.0
	var mesh := CylinderMesh.new()
	mesh.top_radius = radius
	mesh.bottom_radius = radius
	mesh.height = 1.0
	mesh.radial_segments = 6
	_seg_a = MeshInstance3D.new()
	_seg_a.mesh = mesh
	_seg_a.material_override = mat
	add_child(_seg_a)
	_seg_b = MeshInstance3D.new()
	_seg_b.mesh = mesh
	_seg_b.material_override = mat
	add_child(_seg_b)

	var body := StaticBody3D.new()
	body.collision_layer = 4
	body.collision_mask = 0
	body.add_to_group("grabbable")
	add_child(body)
	_shape_a = CollisionShape3D.new()
	_shape_a.shape = _box_a
	body.add_child(_shape_a)
	_shape_b = CollisionShape3D.new()
	_shape_b.shape = _box_b
	body.add_child(_shape_b)

	var anchor_mat := StandardMaterial3D.new()
	anchor_mat.albedo_color = Color(1.0, 0.7, 0.28)
	anchor_mat.emission_enabled = true
	anchor_mat.emission = Color(1.0, 0.7, 0.28)
	anchor_mat.emission_energy_multiplier = 3.0
	var anchor_mesh := SphereMesh.new()
	anchor_mesh.radius = 0.09
	anchor_mesh.height = 0.18
	for p in [anchor_a, anchor_b]:
		var m := MeshInstance3D.new()
		m.mesh = anchor_mesh
		m.material_override = anchor_mat
		add_child(m)
		m.global_position = p
	_update_segments()

## Called by the player each physics step while their feet ride this cable.
## Uniform tension T through both segments; the foot is the V vertex.
func apply_load(state: PhysicsDirectBodyState3D, point: Vector3, offset: Vector3, body_mass: float) -> float:
	loaded = true
	load_point = point
	var da := anchor_a - point
	var db := anchor_b - point
	var la := da.length()
	var lb := db.length()
	if la < 0.001 or lb < 0.001:
		return 0.0
	var stretch := la + lb - rest_length
	if stretch <= 0.0:
		return 0.0
	var dir_a := da / la
	var dir_b := db / lb
	var v := state.linear_velocity + state.angular_velocity.cross(offset)
	var c := 2.0 * sqrt(stiffness * body_mass) * damping_ratio
	var t := stiffness * stretch - c * 0.5 * (v.dot(dir_a) + v.dot(dir_b))
	t = clampf(t, 0.0, 90000.0)
	state.apply_force(dir_a * t, offset)
	state.apply_force(dir_b * t, offset)
	return t

func _physics_process(delta: float) -> void:
	if loaded:
		_vertex = load_point
	else:
		_vertex = _vertex.lerp((anchor_a + anchor_b) * 0.5, 1.0 - exp(-12.0 * delta))
	_update_segments()
	loaded = false

func _update_segments() -> void:
	Geom.place_segment(_seg_a, anchor_a, _vertex)
	Geom.place_segment(_seg_b, _vertex, anchor_b)
	_place_collision(_shape_a, _box_a, anchor_a, _vertex)
	_place_collision(_shape_b, _box_b, _vertex, anchor_b)

func _place_collision(shape: CollisionShape3D, box: BoxShape3D, a: Vector3, b: Vector3) -> void:
	var len := a.distance_to(b)
	if len < 0.01:
		shape.disabled = true
		return
	shape.disabled = false
	box.size = Vector3(radius * 2.2, len, radius * 2.2)
	shape.global_transform = Transform3D(Geom.segment_rotation(a, b), (a + b) * 0.5)

func closest_point(p: Vector3) -> Dictionary:
	var ab := anchor_b - anchor_a
	var t := clampf((p - anchor_a).dot(ab) / ab.length_squared(), 0.0, 1.0)
	var q := anchor_a + ab * t
	return {"point": q, "t": t, "dist": p.distance_to(q)}

func tangent() -> Vector3:
	return (anchor_b - anchor_a).normalized()