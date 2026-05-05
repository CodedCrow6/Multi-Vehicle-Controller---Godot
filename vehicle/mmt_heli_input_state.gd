# res://vehicle/mmt_heli_input_state.gd
extends RefCounted
class_name MMTHeliInputState

# --- Analog Inputs ---

## Collective input [0, 1]. Controls the main rotor's overall lift.
## 0 = minimum lift, 1 = maximum lift.
var collective_intent: float = 0.0

## Cyclic pitch input [-1, 1]. Controls forward/backward tilt.
## Negative = pitch forward (accelerate), Positive = pitch backward (decelerate).
var cyclic_pitch_intent: float = 0.0

## Cyclic roll input [-1, 1]. Controls left/right tilt.
## Negative = roll left, Positive = roll right.
var cyclic_roll_intent: float = 0.0

## Yaw pedal input [-1, 1]. Controls nose direction.
## Negative = yaw nose left, Positive = yaw nose right.
var yaw_pedal_intent: float = 0.0

# Represents a persistent state for the engine, not a one-shot trigger.
var engine_run: bool = false

func reset() -> void:
	collective_intent   = 0.0
	cyclic_pitch_intent = 0.0
	cyclic_roll_intent  = 0.0
	yaw_pedal_intent    = 0.0
	# Ensure the engine is off in a default/reset state.
	engine_run          = false
