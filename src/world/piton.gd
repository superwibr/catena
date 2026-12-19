class_name Piton
extends StaticBody3D
## A wall anchor. Feet clip to clip_point(), which sits slightly proud of
## the wall so the capsule clears the surface while hanging.

func _ready() -> void:
	collision_layer = 2
	collision_mask = 0
	add_to_group("piton")
	add_to_group("grabbable")
	var shape := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = Vector3(0.16, 0.16, 0.45)
	shape.shape = box
	add_child(shape)
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color(0.3, 0.22, 0.16)
	mat.metallic = 0.6
	mat.roughness = 0.5
	var mesh := MeshInstance3D.new()
	var bm := BoxMesh.new()
	bm.size = box.size
	mesh.mesh = bm
	mesh.material_override = mat
	add_child(mesh)
	var tip_mat := StandardMaterial3D.new()
	tip_mat.albedo_color = Color(1.0, 0.7, 0.28)
	tip_mat.emission_enabled = true
	tip_mat.emission = Color(1.0, 0.7, 0.28)
	tip_mat.emission_energy_multiplier = 4.0
	var tip := MeshInstance3D.new()
	var sm := SphereMesh.new()
	sm.radius = 0.07
	sm.height = 0.14
	tip.mesh = sm
	tip.material_override = tip_mat
	add_child(tip)
	tip.position = Vector3(0, 0, -0.24)

func clip_point() -> Vector3:
	return global_position + (-global_basis.z) * 0.3