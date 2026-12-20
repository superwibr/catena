extends Node3D
## The greybox level. Structure (walls, ledge, pitons, cables, lights, spawn,
## player) lives in level.tscn. This script handles environment settings,
## procedural backdrop dressing, group registration, and the fall-reset.

const KILL_Y := -16.0

var player: Player

@onready var spawn: Marker3D = $Spawn


func _ready() -> void:
	$WallL.add_to_group("grabbable")
	$WallR.add_to_group("grabbable")
	$Ledge.add_to_group("grabbable")

	$KeyLight.rotation_degrees = Vector3(-52, -30, 0)
	$RimLight.rotation_degrees = Vector3(20, 140, 0)

	_build_environment()
	_build_backdrop()

	player = $Player
	player.spawn_position = spawn.global_position

	var hud := preload("res://ui/hud.tscn").instantiate()
	hud.setup(player)
	add_child(hud)


func _physics_process(_delta: float) -> void:
	if player and player.global_position.y < KILL_Y:
		player.respawn()


func _build_environment() -> void:
	var environment := Environment.new()
	environment.background_mode = Environment.BG_SKY

	var sky_material := ProceduralSkyMaterial.new()
	sky_material.sky_top_color = Color(0.05, 0.08, 0.14)
	sky_material.sky_horizon_color = Color(0.7, 0.35, 0.2)
	sky_material.ground_bottom_color = Color(0.08, 0.06, 0.07)
	sky_material.ground_horizon_color = Color(0.4, 0.22, 0.15)
	sky_material.sun_angle_max = 25.0

	var sky := Sky.new()
	sky.sky_material = sky_material

	environment.sky = sky
	environment.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	environment.fog_enabled = true
	environment.fog_light_color = Color(0.45, 0.33, 0.28)
	environment.fog_density = 0.014
	environment.fog_sky_affect = 0.4
	environment.tonemap_mode = Environment.TONE_MAPPER_FILMIC
	environment.glow_enabled = true
	environment.glow_intensity = 0.5
	environment.glow_bloom = 0.15

	var world_environment := WorldEnvironment.new()
	world_environment.environment = environment
	add_child(world_environment)


func _build_backdrop() -> void:
	var random := RandomNumberGenerator.new()
	random.seed = 7

	var material := StandardMaterial3D.new()
	material.albedo_color = Color(0.09, 0.1, 0.13)
	material.roughness = 1.0

	for index in 14:
		var angle := random.randf_range(0, TAU)
		var radius := random.randf_range(38, 85)
		var height := random.randf_range(70, 160)
		var width := random.randf_range(5, 13)

		var mesh := BoxMesh.new()
		mesh.size = Vector3(width, height, width)

		var pillar := MeshInstance3D.new()
		pillar.mesh = mesh
		pillar.material_override = material
		add_child(pillar)

		pillar.global_position = Vector3(cos(angle) * radius, height * 0.5 - 35.0, sin(angle) * radius)