class_name Geom
## Shared placement helpers.
## Cylinder meshes used here must have height = 1.0.
## Segments are built from explicit orthonormal columns with the length
## baked into the Y column, so stretching can never shear the mesh.


static func place_segment(mesh_instance: MeshInstance3D, point_a: Vector3, point_b: Vector3) -> void:
	var delta := point_b - point_a
	var length := delta.length()

	if length < 0.01:
		mesh_instance.visible = false
		return

	mesh_instance.visible = true

	var y_axis := delta / length

	var reference := Vector3.UP
	if absf(y_axis.dot(reference)) > 0.99:
		reference = Vector3.FORWARD

	var x_axis := reference.cross(y_axis).normalized()
	var z_axis := x_axis.cross(y_axis)

	var basis := Basis(x_axis, y_axis * length, z_axis)
	var midpoint := (point_a + point_b) * 0.5

	mesh_instance.global_transform = Transform3D(basis, midpoint)


static func segment_rotation(point_a: Vector3, point_b: Vector3) -> Basis:
	var direction := (point_b - point_a).normalized()

	var reference := Vector3.UP
	if absf(direction.dot(reference)) > 0.99:
		reference = Vector3.FORWARD

	var x_axis := reference.cross(direction).normalized()
	var z_axis := x_axis.cross(direction)

	return Basis(x_axis, direction, z_axis)