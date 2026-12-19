extends Node3D
## The greybox, built in code so every span and anchor is a tweakable number.
## Layers: 1 walls/ledge · 2 pitons · 4 cables · 8 player.
## Player mask = 3 (collides walls+pitons only). Aim ray mask = 7 (hits all).

const WALL_GAP := 14.0
const WALL_H := 22.0
const WALL_W := 12.0
const KILL_Y := -16.0

var player: Player

func _ready() -> void:
	_build_environment()
	var wall_mat := StandardMaterial3D.new()
	wall_mat.albedo_color = Color(0.13, 0.14, 0.17)
	wall_mat.roughness = 0.9
	_make_box(Vector3(-WALL_GAP * 0.5 - 0.5, WALL_H * 0.5 - 1.0, 0), Vector3(1, WALL_H, WALL_W), wall_mat, true)
	_make_box(Vector3(WALL_GAP * 0.5 + 0.5, WALL_H * 0.5 - 1.0, 0), Vector3(1, WALL_H, WALL_W), wall_mat, true)

	var ledge_mat := StandardMaterial3D.new()
	ledge_mat.albedo_color = Color(0.35, 0.2, 0.14)
	ledge_mat.roughness = 0.8
	_make_box(Vector3(-6.2, 3.2, 0), Vector3(2.4, 0.35, 2.4), ledge_mat, true)

	_build_pitons()
	_build_cables()
	_build_backdrop()

	player = preload("res://player/player.tscn").instantiate()
	add_child(player)
	player.spawn_position = Vector3(-6.0, 4.6, 0)
	player.global_position = player.spawn_position

	var hud := preload("res://ui/hud.gd").new()
	hud.setup(player)
	add_child(hud)

func _physics_process(_delta: float) -> void:
	if player and player.global_position.y < KILL_Y:
		player.respawn()

func _make_box(pos: Vector3, size: Vector3, mat: StandardMaterial3D, grabbable: bool) -> StaticBody3D:
	var body := StaticBody3D.new()
	body.collision_layer = 1
	if grabbable:
		body.add_to_group("grabbable")
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = size
	shape.shape = box
	body.add_child(shape)
	var mesh := MeshInstance3D.new()
	var bm := BoxMesh.new()
	bm.size = size
	mesh.mesh = bm
	mesh.material_override = mat
	body.add_child(mesh)
	add_child(body)
	body.global_position = pos
	return body

func _build_pitons() -> void:
	var left_x := -WALL_GAP * 0.5 + 0.15
	var right_x := WALL_GAP * 0.5 - 0.15
	for y in [3.5, 6.5, 9.5, 12.5, 15.5]:
		for z in [-3.5, 0.0, 3.5]:
			_place_piton(Vector3(left_x, y, z), Vector3.RIGHT)
	for y in [5.0, 8.0, 11.0, 14.0, 17.0]:
		for z in [-2.0, 2.0]:
			_place_piton(Vector3(right_x, y, z), Vector3.LEFT)

func _place_piton(pos: Vector3, normal: Vector3) -> void:
	var p := Piton.new()
	add_child(p)
	p.global_position = pos
	p.look_at(pos + normal, Vector3.UP)

func _build_cables() -> void:
	var lx := -WALL_GAP * 0.5
	var rx := WALL_GAP * 0.5
	_add_cable(Vector3(lx, 5.0, 0.0), Vector3(rx, 6.0, 0.0))
	_add_cable(Vector3(lx, 8.5, -2.5), Vector3(rx, 9.5, 2.5))
	_add_cable(Vector3(lx, 13.5, 3.0), Vector3(rx, 12.0, -3.0))
	_add_cable(Vector3(lx, 18.0, -3.0), Vector3(rx, 10.5, 3.0))

func _add_cable(a: Vector3, b: Vector3) -> void:
	var c := Cable.new()
	c.setup(a, b)
	add_child(c)

func _build_backdrop() -> void:
	var rng := RandomNumberGenerator.new()
	rng.seed = 7
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.09, 0.1, 0.13)
	mat.roughness = 1.0
	for i in 14:
		var ang := rng.randf_range(0, TAU)
		var rad := rng.randf_range(38, 85)
		var h := rng.randf_range(70, 160)
		var w := rng.randf_range(5, 13)
		var m := MeshInstance3D.new()
		var bm := BoxMesh.new()
		bm.size = Vector3(w, h, w)
		m.mesh = bm
		m.material_override = mat
		add_child(m)
		m.global_position = Vector3(cos(ang) * rad, h * 0.5 - 35.0, sin(ang) * rad)

func _build_environment() -> void:
	var env := Environment.new()
	env.background_mode = Environment.BG_SKY
	var pm := ProceduralSkyMaterial.new()
	pm.sky_top_color = Color(0.05, 0.08, 0.14)
	pm.sky_horizon_color = Color(0.7, 0.35, 0.2)
	pm.ground_bottom_color = Color(0.08, 0.06, 0.07)
	pm.ground_horizon_color = Color(0.4, 0.22, 0.15)
	pm.sun_angle_max = 25.0
	var sky := Sky.new()
	sky.sky_material = pm
	env.sky = sky
	env.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	env.fog_enabled = true
	env.fog_light_color = Color(0.45, 0.33, 0.28)
	env.fog_density = 0.014
	env.fog_sky_affect = 0.4
	env.tonemap_mode = Environment.TONE_MAPPER_FILMIC
	env.glow_enabled = true
	env.glow_intensity = 0.5
	env.glow_bloom = 0.15
	var we := WorldEnvironment.new()
	we.environment = env
	add_child(we)

	var key := DirectionalLight3D.new()
	key.rotation_degrees = Vector3(-52, -30, 0)
	key.light_color = Color(1.0, 0.82, 0.65)
	key.light_energy = 1.3
	key.shadow_enabled = true
	add_child(key)
	var rim := DirectionalLight3D.new()
	rim.rotation_degrees = Vector3(20, 140, 0)
	rim.light_color = Color(0.3, 0.8, 1.0)
	rim.light_energy = 0.4
	add_child(rim)