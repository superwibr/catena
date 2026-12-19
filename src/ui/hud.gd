extends CanvasLayer
## Crosshair, live physics readout, controls. Readouts are the tuning tool:
## watch tension while you swing to feel what stiffness/damping are doing.

var player: Player
var status: Label
var controls: Label
var title: Label
var crosshair: Crosshair

class Crosshair extends Control:
	func _draw() -> void:
		var col := Color(0.2, 0.9, 1.0, 0.9)
		draw_line(Vector2(-10, 0), Vector2(-4, 0), col, 2.0)
		draw_line(Vector2(4, 0), Vector2(10, 0), col, 2.0)
		draw_line(Vector2(0, -10), Vector2(0, -4), col, 2.0)
		draw_line(Vector2(0, 4), Vector2(0, 10), col, 2.0)
		draw_circle(Vector2.ZERO, 1.6, col)

func setup(p: Player) -> void:
	player = p

func _ready() -> void:
	layer = 5
	status = _label(15, Color(0.87, 0.93, 0.97))
	add_child(status)
	controls = _label(13, Color(0.62, 0.72, 0.8))
	controls.text = "LMB / RMB  fire · release winch (per arm)\nSHIFT  reel in      E  clip / unclip feet\nSPACE  hop off     WASD  sway · roll on cable\nR  reset           ESC  free mouse"
	add_child(controls)
	title = _label(13, Color(1.0, 0.7, 0.28))
	title.text = "TETHER // traversal greybox 0.1"
	add_child(title)
	crosshair = Crosshair.new()
	crosshair.mouse_filter = Control.MOUSE_FILTER_IGNORE
	add_child(crosshair)

func _label(size: int, col: Color) -> Label:
	var l := Label.new()
	l.add_theme_font_size_override("font_size", size)
	l.add_theme_color_override("font_color", col)
	l.add_theme_color_override("font_outline_color", Color(0.02, 0.03, 0.05, 0.9))
	l.add_theme_constant_override("outline_size", 5)
	l.mouse_filter = Control.MOUSE_FILTER_IGNORE
	return l

func _process(_delta: float) -> void:
	var vp := get_viewport().get_visible_rect().size
	if player:
		status.text = player.get_hud_text()
	status.position = Vector2(14, 12)
	controls.position = Vector2(14, vp.y - 108)
	title.position = Vector2(vp.x - 250, 12)
	crosshair.position = vp * 0.5