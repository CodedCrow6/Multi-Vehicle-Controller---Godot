# res://vehicle/mmt_vehicle_input_state.gd
extends RefCounted
class_name MMTVehicleInputState

# ============================================================================
# MMT Vehicle Input State
#
# Design Pattern: Shared Data Object
#
# The controller (Player/AI) writes to this object every frame.
# The MMTVehicleBody reads from this object every frame.
#
# They share the same reference, making it thread-safe for physics
# operations without needing signals or polling.
#
# Naming Conventions:
#   *_intent  -> Driver's intention (an analog value from 0 to 1).
#   *_pulse   -> A single-frame event that is cleared by the vehicle
#                after being read.
# ============================================================================


# ----------------------------------------------------------------------------
# ANALOG INPUTS
# ----------------------------------------------------------------------------

## Driver's intent to move forward [0, 1].
## In a vehicle with automatic transmission, the controller only needs to
## express the desire to "go forward." The vehicle's own `auto_reverse`
## logic is responsible for determining if braking is needed first.
var throttle_forward: float = 0.0

## Driver's intent to move backward [0, 1].
var throttle_back: float = 0.0

## Steering axis [-1, 1]. A positive value steers left, which is
## consistent with the semantics of Input.get_axis("right", "left").
var steer_axis: float = 0.0

## Brake intent [0, 1]. This is independent of the throttle and is
## used for parking or emergency braking scenarios.
var brake: float = 0.0


# ----------------------------------------------------------------------------
# PULSE EVENTS (SINGLE-FRAME)
# ----------------------------------------------------------------------------

## Request to shift up a gear.
var shift_up_pulse: bool = false

## Request to shift down a gear.
var shift_down_pulse: bool = false

## Request to toggle between automatic and manual shifting.
var toggle_auto_shift_pulse: bool = false


# ----------------------------------------------------------------------------
# UTILITY METHODS
# ----------------------------------------------------------------------------

## Called by the vehicle at the end of its _physics_process loop.
## This clears all single-frame pulses to prevent them from being
## triggered repeatedly.
func consume_pulses() -> void:
	shift_up_pulse          = false
	shift_down_pulse        = false
	toggle_auto_shift_pulse = false

## Resets all inputs to their default (zero) state.
## Useful for scenarios like AI control handover or as a vehicle failsafe.
func reset() -> void:
	throttle_forward        = 0.0
	throttle_back           = 0.0
	steer_axis              = 0.0
	brake                   = 0.0
	shift_up_pulse          = false
	shift_down_pulse        = false
	toggle_auto_shift_pulse = false
