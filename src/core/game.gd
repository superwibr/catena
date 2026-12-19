extends Node
## Autoload. Bindings live here in code so they are visible in one place.
## Move them into Project Settings > Input Map once the scheme settles.

func _ready() -> void:
	_mouse("fire_left", MOUSE_BUTTON_LEFT)
	_mouse("fire_right", MOUSE_BUTTON_RIGHT)
	_key("winch", KEY_SHIFT)
	_key("clip_feet", KEY_E)
	_key("jump", KEY_SPACE)
	_key("reset", KEY_R)
	_key("move_forward", KEY_W)
	_key("move_back", KEY_S)
	_key("move_left", KEY_A)
	_key("move_right", KEY_D)

func _ensure(action: String) -> void:
	if not InputMap.has_action(action):
		InputMap.add_action(action)

func _key(action: String, keycode: Key) -> void:
	_ensure(action)
	var e := InputEventKey.new()
	e.physical_keycode = keycode
	InputMap.action_add_event(action, e)

func _mouse(action: String, button: MouseButton) -> void:
	_ensure(action)
	var e := InputEventMouseButton.new()
	e.button_index = button
	InputMap.action_add_event(action, e)