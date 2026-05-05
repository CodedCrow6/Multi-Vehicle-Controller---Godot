# res://vehicle/mmt_heli_player_controller.gd
extends MMTBaseController
class_name MMTHeliPlayerController

@export_group("Input Actions")
@export var action_pitch_fwd   : String = "pitch_fwd"
@export var action_pitch_back  : String = "pitch_back"
@export var action_roll_left   : String = "roll_left"
@export var action_roll_right  : String = "roll_right"
@export var action_yaw_left    : String = "yaw_left"
@export var action_yaw_right   : String = "yaw_right"
@export var action_col_up      : String = "collective_up"
@export var action_col_down    : String = "collective_down"


func _create_input_state() -> RefCounted:
	return MMTHeliInputState.new()


func _compute_input(_delta: float) -> void:
	var state := _input_state as MMTHeliInputState
	if not state:
		return

	state.engine_run = true

	# Cyclic and yaw inputs are for attitude control and auto-center.
	state.cyclic_pitch_intent = Input.get_axis(action_pitch_back, action_pitch_fwd)
	state.cyclic_roll_intent  = Input.get_axis(action_roll_left,  action_roll_right)
	state.yaw_pedal_intent    = Input.get_axis(action_yaw_left,   action_yaw_right)

	# Collective input directly maps to the axis value. It is not cumulative,
	# providing immediate and absolute control (-1 for down, +1 for up).
	state.collective_intent = Input.get_axis(action_col_down, action_col_up)
