extends Node
## Autoload. Every input binding lives here so the scheme is readable
## in one place. Move these into Project Settings > Input Map once settled.


func _ready() -> void:
	_mouse("fire_left", MOUSE_BUTTON_LEFT)
	_mouse("fire_right", MOUSE_BUTTON_RIGHT)

	_key("reel_left", KEY_Q)
	_key("reel_right", KEY_E)
	_key("reel_out_modifier", KEY_SHIFT)

	_key("feet_focus", KEY_ALT)
	_key("tuck", KEY_C)
	_key("interact", KEY_SPACE)

	_key("move_forward", KEY_W)
	_key("move_back", KEY_S)
	_key("move_left", KEY_A)
	_key("move_right", KEY_D)

	_key("reset", KEY_R)


func _ensure_action(action_name: String) -> void:
	if not InputMap.has_action(action_name):
		InputMap.add_action(action_name)


func _key(action_name: String, keycode: Key) -> void:
	_ensure_action(action_name)

	var event := InputEventKey.new()
	event.physical_keycode = keycode

	InputMap.action_add_event(action_name, event)


func _mouse(action_name: String, button: MouseButton) -> void:
	_ensure_action(action_name)

	var event := InputEventMouseButton.new()
	event.button_index = button

	InputMap.action_add_event(action_name, event)