class_name Geom
## Shared helpers. Cylinder meshes used with this must have height = 1.0.
## Segments are built from explicit orthonormal columns with the length
## baked into the Y column, so the stretch always runs along the segment
## itself — never along a world axis — and can never shear the mesh.

static func place_segment(mi: MeshInstance3D, a: Vector3, b: Vector3) -> void:
	var d := b - a
	var len := d.length()
	if len < 0.01:
		mi.visible = false
		return
	mi.visible = true
	var y := d / len
	var ref := Vector3.UP
	if absf(y.dot(ref)) > 0.99:
		ref = Vector3.FORWARD
	var x := ref.cross(y).normalized()
	var z := x.cross(y)
	mi.global_transform = Transform3D(Basis(x, y * len, z), (a + b) * 0.5)

static func segment_rotation(a: Vector3, b: Vector3) -> Basis:
	var dir := (b - a).normalized()
	var ref := Vector3.UP
	if absf(dir.dot(ref)) > 0.99:
		ref = Vector3.FORWARD
	var x := ref.cross(dir).normalized()
	var z := x.cross(dir)
	return Basis(x, dir, z)