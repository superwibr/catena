class_name CableAttachment
extends Node3D

## Marks a point on a RigidBody3D (a hand, foot, clip, hook) that can grab
## a TautCable. The attachment finds the parent rigid body, computes the
## local offset from body origin to itself, and hands both to the cable.
##
## Usage:
##     attachment.grab(cable)                  # FREE: slides under physics
##     attachment.grab(cable, SlideMode.CONTROLLED)
##     attachment.set_target_arc(3.0)          # drive position (winch)
##     attachment.slide_by(0.1)                # increment this frame
##     attachment.release()
##
## Other systems only need:
##   * call `grab` when the clip touches the cable
##   * call `release` when it lets go
##   * optionally call `slide_by` or `set_target_arc` for a controlled pulley
## Nothing else is needed — momentum is preserved automatically because the
## cable holds only a reference to the rigid body, never modifies velocity.

## Default mode for `grab` calls that don't override it.
@export var default_mode: TautCable.SlideMode = TautCable.SlideMode.FREE

signal attached()
signal detached()

var _cable: TautCable
var _load: TautCable.Load

# ----------------------------------------------------------------------
#  Public API
# ----------------------------------------------------------------------

## Attach to a cable. Returns false if this attachment is already attached
## to one, or if no RigidBody3D ancestor is found.
func grab(cable: TautCable, mode: TautCable.SlideMode = default_mode) -> bool:
	if _load:
		push_warning("CableAttachment already attached to a cable")
		return false

	var body := _find_rigidbody()
	if not body:
		push_error("CableAttachment: no RigidBody3D ancestor")
		return false

	# Local offset from the body origin to this attachment point. The
	# cable will re-derive the world position each tick from the body's
	# current transform, so this offset is valid for the lifetime of
	# the attachment.
	var local_offset := body.global_transform.affine_inverse() * global_position

	_cable = cable
	_load = cable.add_load(body, local_offset, mode)
	attached.emit()
	return true

## Detach from the cable. Rigid body keeps its velocity.
func release() -> void:
	if not _load:
		return
	_cable.remove_load(_load)
	_load = null
	_cable = null
	detached.emit()

## Is this attachment currently holding onto a cable?
func is_attached() -> bool:
	return _load != null

## Current position along the cable in metres from anchor A.
## Returns -1.0 if not attached.
func arc_position() -> float:
	return _load.arc if _load else -1.0

## CONTROLLED mode: set the desired arc position along the cable.
## The cable will apply a servo force to move the load there.
func set_target_arc(arc: float) -> void:
	if _load and _load.mode == TautCable.SlideMode.CONTROLLED:
		_load.target_arc = arc

## CONTROLLED mode: slide by a relative amount. Call this each physics tick
## with (speed * delta). Clamps the target to the cable's bounds.
func slide_by(delta_arc: float) -> void:
	if not _load or _load.mode != TautCable.SlideMode.CONTROLLED:
		return
	if _load.target_arc < 0.0:
		_load.target_arc = _load.arc
	_load.target_arc = clamp(_load.target_arc + delta_arc, 0.0, _cable.rest_length)

# ----------------------------------------------------------------------
#  Auto-attach helpers
# ----------------------------------------------------------------------

## Find the nearest cable within `grab_radius` of this attachment's
## current world position. Returns {} if none is close enough; otherwise
## a dict with the closest_point_to fields plus a `cable` key.
func find_attachable_cable(grab_radius: float = 0.3) -> Dictionary:
	var best := {}
	var best_dist := grab_radius
	for cable in TautCable.find_all(get_tree()):
		var result: Dictionary = cable.closest_point_to(global_position)
		if result.is_empty():
			continue
		if result.distance < best_dist:
			best_dist = result.distance
			best = result
			best["cable"] = cable
	return best

## Convenience: find the nearest cable within `grab_radius` and attach
## to it. Returns true if attached, false if nothing was in range.
func auto_grab(grab_radius: float = 0.3,
		mode: TautCable.SlideMode = default_mode) -> bool:
	var hit := find_attachable_cable(grab_radius)
	if hit.is_empty():
		return false
	return grab(hit.cable, mode)

## Optional: release if the load has slid past either anchor. Useful
## for free-sliding clips on a finite cable (e.g., a pulley that rolls
## off the end of a zipline). Returns true if it released.
func release_if_past_anchor() -> bool:
	if not _load:
		return false
	var total := _cable.get_extension() + _cable.rest_length
	if _load.arc <= 0.0 or _load.arc >= total:
		release()
		return true
	return false

# ----------------------------------------------------------------------
#  Internal
# ----------------------------------------------------------------------

func _find_rigidbody() -> RigidBody3D:
	var node: Node = get_parent()
	while node:
		if node is RigidBody3D:
			return node
		node = node.get_parent()
	return null