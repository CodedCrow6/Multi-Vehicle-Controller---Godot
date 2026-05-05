class_name CamRig
extends Node3D

# --- Camera Control Parameters ---
@export var max_pitch_deg: float = 45
@export var min_pitch_deg: float = -45
@export var max_zoom: float = 20
@export var min_zoom: float = 4
@export var zoom_step: float = 2
@export var zoom_y_step: float = 0.15
@export var vertical_sensitivity: float = 0.002
@export var horizontal_sensitivity: float = 0.002
@export var cam_y_offset: float = 4.0
@export var cam_lerp_speed: float = 16.0
@export var cam_target: Node3D

@onready var _spring_arm: SpringArm3D = get_node("SpringArm3D")
@onready var _current_zoom: float = 8

var _current_y_offset: float = cam_y_offset

func _ready() -> void:
	# Decouples the camera rig's transform from its parent, allowing independent movement.
	self.top_level = true
	# Capture the mouse cursor on startup.
	Input.set_mouse_mode(Input.MOUSE_MODE_CAPTURED)
	var pause_menu = get_tree().root.get_node("GlobalUI/PauseMenu")
	pause_menu.visibility_changed.connect(_on_pause_menu_visibility_changed)

func _input(event: InputEvent) -> void:
	# Toggle mouse capture mode when the ESC key is pressed.
	#if event is InputEventKey and event.keycode == KEY_ESCAPE and event.pressed:
		#if Input.get_mouse_mode() == Input.MOUSE_MODE_CAPTURED:
			#Input.set_mouse_mode(Input.MOUSE_MODE_VISIBLE)
		#else:
			#Input.set_mouse_mode(Input.MOUSE_MODE_CAPTURED)
		#return # Prevent further input processing this frame after toggling.

	# Ignore mouse input if the cursor is not captured.
	if Input.get_mouse_mode() != Input.MOUSE_MODE_CAPTURED:
		return

	if event is InputEventMouseMotion:
		# Rotate the camera based on mouse movement.
		rotation.y -= event.relative.x * horizontal_sensitivity
		rotation.y = wrapf(rotation.y, 0.0, TAU)

		rotation.x -= event.relative.y * vertical_sensitivity
		rotation.x = clamp(rotation.x, deg_to_rad(min_pitch_deg), deg_to_rad(max_pitch_deg))

	if event is InputEventMouseButton:
		# Adjust zoom level with the mouse wheel.
		if event.is_pressed():
			if event.button_index == MOUSE_BUTTON_WHEEL_UP and _current_zoom > min_zoom:
				_current_zoom -= zoom_step
				cam_y_offset -= zoom_y_step
			if event.button_index == MOUSE_BUTTON_WHEEL_DOWN and _current_zoom < max_zoom:
				_current_zoom += zoom_step
				cam_y_offset += zoom_y_step

func _physics_process(delta: float) -> void:
	# Smoothly interpolate to the target zoom level.
	_spring_arm.spring_length = lerp(_spring_arm.spring_length, _current_zoom, delta * cam_lerp_speed)

	# Smoothly follow the target's position with a vertical offset.
	_current_y_offset = lerp(_current_y_offset, cam_y_offset, delta * cam_lerp_speed)
	self.global_position = cam_target.global_position + Vector3(0, _current_y_offset, 0)

	# Handle camera rotation with a gamepad joystick.
	var joy_stick_input: Vector2 = Input.get_vector("cam_rotate_down", "cam_rotate_up", "cam_rotate_left", "cam_rotate_right")
	self.rotation.y -= joy_stick_input.y * horizontal_sensitivity * 1000 * delta
	self.rotation.y = wrapf(self.rotation.y, 0.0, TAU)
	self.rotation.x -= joy_stick_input.x * vertical_sensitivity * 1000 * delta
	self.rotation.x = clamp(self.rotation.x, deg_to_rad(min_pitch_deg), deg_to_rad(max_pitch_deg))
	
func _on_pause_menu_visibility_changed():
	var pause_menu = get_tree().root.get_node("GlobalUI/PauseMenu")
	if pause_menu.visible:
		Input.set_mouse_mode(Input.MOUSE_MODE_VISIBLE)
	else:
		Input.set_mouse_mode(Input.MOUSE_MODE_CAPTURED)
