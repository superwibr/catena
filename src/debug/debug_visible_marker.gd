extends Marker3D

@export var debug_color: Color = Color.CYAN
@export var radius: float = 0.1

func _ready() -> void:
	if not OS.is_debug_build():
		return
	var mesh_instance := MeshInstance3D.new()
	var sphere := SphereMesh.new()
	sphere.radius = radius
	sphere.height = radius * 2.0
	var mat := StandardMaterial3D.new()
	mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	mat.albedo_color = debug_color
	sphere.material = mat
	mesh_instance.mesh = sphere
	add_child(mesh_instance)
