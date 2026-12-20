extends CanvasLayer
## Crosshair, live physics readout, and the control reference.
## The crosshair turns amber while Alt (feet focus) is held, so the current
## targeting mode is always perceptible.

var player: Player

@onready var overlay: Control = $Overlay
@onready var status: Label = $Overlay/Status
@onready var controls: Label = $Overlay/Controls
@onready var title: Label = $Overlay/Title


func setup(target_player: Player) -> void:
	player = target_player


func _ready() -> void:
	_style_label(status, 15, Color(0.87, 0.93, 0.97))
	_style_label(controls, 13, Color(0.62, 0.72, 0.8))
	_style_label(title, 13, Color(1.0, 0.7, 0.28))

	controls.text = "LMB / RMB        hook left / right\nQ / E            reel in left / right\nSHIFT + Q / E    reel out left / right\nALT + LMB / RMB  clip / unclip foot left / right\nA / D            roll on cable · sway\nW / S            sway\nC (hold)         curl legs\nSPACE (hold)     brake pulleys · (press) hop off piton\nR                reset        ESC  free mouse"
	title.text = "CATENA (greybox)"

	overlay.draw.connect(_draw_crosshair)


func _process(_delta: float) -> void:
	var viewport_size := get_viewport().get_visible_rect().size

	if player:
		status.text = player.get_hud_text()

	status.position = Vector2(14, 12)
	controls.position = Vector2(14, viewport_size.y - 170)
	title.position = Vector2(viewport_size.x - 260, 12)

	overlay.queue_redraw()


func _style_label(label: Label, font_size: int, color: Color) -> void:
	label.add_theme_font_size_override("font_size", font_size)
	label.add_theme_color_override("font_color", color)
	label.add_theme_color_override("font_outline_color", Color(0.02, 0.03, 0.05, 0.9))
	label.add_theme_constant_override("outline_size", 5)


func _draw_crosshair() -> void:
	var center := overlay.size * 0.5

	var color := Color(0.2, 0.9, 1.0, 0.9)
	if player and player.feet_focus_active():
		color = Color(1.0, 0.7, 0.28, 0.95)

	overlay.draw_line(center + Vector2(-10, 0), center + Vector2(-4, 0), color, 2.0)
	overlay.draw_line(center + Vector2(4, 0), center + Vector2(10, 0), color, 2.0)
	overlay.draw_line(center + Vector2(0, -10), center + Vector2(0, -4), color, 2.0)
	overlay.draw_line(center + Vector2(0, 4), center + Vector2(0, 10), color, 2.0)
	overlay.draw_circle(center, 1.6, color)