# PauseMenu.gd
extends CanvasLayer

func _ready():
	visible = false
	%BTMBtn.pressed.connect(_on_back_pressed)
	%ExitBtn.pressed.connect(_on_exit)
	get_tree().node_added.connect(_on_node_added)

func _input(event):
	if event.is_action_pressed("ui_cancel"):
		visible = !visible
		get_tree().paused = visible

func _on_back_pressed():
	# Ensure the game is unpaused when returning to the main menu.
	get_tree().paused = false
	SceneManager.go_to_menu()
	
func _on_exit():
	get_tree().quit()
	
# This ensures the pause menu doesn't persist if we return to the main menu.
func _on_node_added(node):
	# The root node of the main menu scene must be named "MainMenu".
	if node.name == "MainMenu":
		visible = false
		get_tree().paused = false
