# GlobalUI.gd
extends CanvasLayer

var pause_menu_scene = preload("res://levels/pause_menu.tscn")
var pause_menu_instance

func _ready():
	# Set a high layer number to ensure this UI is always on top.
	layer = 100 
	
	pause_menu_instance = pause_menu_scene.instantiate()
	add_child(pause_menu_instance)
