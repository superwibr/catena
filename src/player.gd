extends RigidBody3D

# --- TUNING VARIABLES ---
@export var grapple_stiffness: float = 120.0 # How hard the cable pulls (Hooke's Law 'k')
@export var winch_speed: float = 15.0        # How fast we reel in (meters per second)
@export var mouse_sensitivity: float = 0.002

# --- STATE VARIABLES ---
var is_grappled: bool = false
var grapple_point: Vector3 = Vector3.ZERO
var current_tether_length: float = 0.0

var yaw: float = 0.0
var pitch: float = 0.0
var roll: float = 0.0 # Ready for your roll dampening later

# --- NODE REFERENCES ---
@onready var gimbal: Node3D = $Gimbal
@onready var camera: Camera3D = $Gimbal/Camera3D
@onready var raycast: RayCast3D = $Gimbal/Camera3D/RayCast3D


func _unhandled_input(event: InputEvent) -> void:
	if event.is_action_pressed("ui_cancel"):
		Input.mouse_mode = Input.MOUSE_MODE_VISIBLE

	if event is InputEventMouseButton and event.pressed:
		if Input.mouse_mode != Input.MOUSE_MODE_CAPTURED:
			Input.mouse_mode = Input.MOUSE_MODE_CAPTURED

	# 1. Mouse Look (Camera Pitch and Body Yaw)
	if event is InputEventMouseMotion and Input.mouse_mode == Input.MOUSE_MODE_CAPTURED:
		yaw -= event.relative.x * mouse_sensitivity
		pitch = clamp(pitch - event.relative.y * mouse_sensitivity, -1.2, 1.2)
		
		# Construct clean Basis: Yaw first, then Pitch, then Roll
		gimbal.basis = Basis.from_euler(Vector3(pitch, yaw, roll), EULER_ORDER_YXZ)

	# 2. Firing and Releasing the Grapple
	if event.is_action_pressed("fire_grapple"):
		if raycast.is_colliding():
			var collider = raycast.get_collider()
			# Only grapple to things in the "grabbable" group
			if collider.is_in_group("grabbable"):
				is_grappled = true
				grapple_point = raycast.get_collision_point()
				# The initial length is the exact distance to the wall
				current_tether_length = global_position.distance_to(grapple_point)
				
	elif event.is_action_released("fire_grapple"):
		is_grappled = false

func _physics_process(delta: float) -> void:
	# 3. Winching (Shortening the tether)
	if is_grappled and Input.is_action_pressed("winch"):
		current_tether_length -= winch_speed * delta

		print("winching ", current_tether_length, " ", winch_speed * delta)
		
		# Prevent the tether length from going below zero or pulling us through the wall
		var actual_distance = global_position.distance_to(grapple_point)
		if actual_distance < 0.1:
			current_tether_length = actual_distance

	# 4. The Physics: Applying the Virtual Tether Force
	if is_grappled:
		var to_target = grapple_point - global_position
		var distance = to_target.length()
		
		# A cable can only pull, it cannot push. 
		# We only apply force if we are further away than the tether allows.
		if distance > current_tether_length:
			# Hooke's Law: F = -k * x
			# 'x' is how much the cable is stretched beyond its current length
			var stretch_amount = distance - current_tether_length
			var force_magnitude = stretch_amount * grapple_stiffness
			
			# Apply the force towards the grapple point
			print("should be nyooming ", distance, force_magnitude)
			apply_central_force(to_target.normalized() * force_magnitude)
