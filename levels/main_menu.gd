# MainMenu.gd
extends Control

@onready var sedan_button = $CenterContainer/VBoxContainer/SedanButton
@onready var tank_button = $CenterContainer/VBoxContainer/TankButton
@onready var rotorcraft_button = $CenterContainer/VBoxContainer/RotorcraftButton

var loading_thread: Thread = null
var new_scene = null

func _ready():
	sedan_button.pressed.connect(_on_sedan_button_pressed)
	tank_button.pressed.connect(_on_tank_button_pressed)
	rotorcraft_button.pressed.connect(_on_rotorcraft_button_pressed)

func _on_sedan_button_pressed():
	load_level("res://levels/test_sedan.tscn")

func _on_tank_button_pressed():
	load_level("res://levels/test_tank.tscn")

func _on_rotorcraft_button_pressed():
	load_level("res://levels/test_rotorcraft.tscn")

# Initiates level loading on a separate thread to prevent the game from freezing.
func load_level(path: String):
	# Prevent multiple clicks while a level is already loading.
	sedan_button.disabled = true
	tank_button.disabled = true
	rotorcraft_button.disabled = true

	ResourceLoader.load_threaded_request(path)
	
	loading_thread = Thread.new()
	loading_thread.start(_wait_for_scene.bind(path))

# This function runs on a separate thread, polling the loading status.
func _wait_for_scene(path: String):
	while true:
		var status = ResourceLoader.load_threaded_get_status(path)
		if status == ResourceLoader.THREAD_LOAD_LOADED:
			new_scene = ResourceLoader.load_threaded_get(path)
			# Defer scene change to the main thread to avoid unsafe operations.
			call_deferred("_change_scene")
			break
		elif status == ResourceLoader.THREAD_LOAD_FAILED:
			print("Failed to load scene: ", path)
			call_deferred("_reset_buttons")
			break
		
		# Wait for one frame to prevent the thread from consuming 100% CPU.
		await get_tree().process_frame

# Safely switches the scene on the main thread.
func _change_scene():
	if new_scene:
		get_tree().change_scene_to_packed(new_scene)
	
	# Clean up the thread and scene resource.
	if loading_thread:
		loading_thread.wait_to_finish()
		loading_thread = null
	new_scene = null

# Resets button states if loading fails.
func _reset_buttons():
	sedan_button.disabled = false
	tank_button.disabled = false
	rotorcraft_button.disabled = false
	
	if loading_thread:
		loading_thread.wait_to_finish()
		loading_thread = null
