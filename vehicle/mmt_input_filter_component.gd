# res://vehicle/mmt_input_filter_component.gd
extends Node
class_name MMTInputFilterComponent

## =====================================================================
## MMT Input Filter Component
##
## Responsibility: Smooths stepped digital inputs (e.g., from a keyboard)
## to simulate driver limb inertia and ECU Torque Rate Limiting. It also
## receives a `throttle_limit` from the TCS and applies it as a final
## ceiling.
##
## Design: This is a data-processing node. It does not apply forces
## directly but exposes the smoothed signals as properties for upstream
## nodes (e.g., MMTVehicleBody) to read.
## =====================================================================

@export_category("Throttle Ramp")
## Throttle application rate (in 1.0/s). A value of 1.0 means it takes
## 1 second to go from 0% to 100%. Smaller values are smoother; larger
## values are more aggressive.
@export var throttle_rise_rate: float = 2.0
## Throttle release rate (in 1.0/s). How quickly the throttle returns
## to zero, usually faster than the rise rate.
@export var throttle_fall_rate: float = 6.0

@export_category("Brake Ramp")
## Brake application rate. Simulates how quickly the brake pedal is pressed.
@export var brake_rise_rate: float = 8.0
## Brake release rate.
@export var brake_fall_rate: float = 10.0

@export_category("ECU Torque Rate Limiting")
## When enabled, the ECU limits the rate of torque increase to prevent
## wheel spin, especially during standing starts.
@export var enable_torque_rate_limit: bool = true
## The maximum rate of change for the effective throttle per second.
## E.g., 0.8 means the throttle can go from 0 to 100% in no less than 1.25s.
## This acts as a second layer of smoothing on top of the base throttle ramp.
@export var torque_rate_limit: float = 1.5

# -- Smoothed output signals (read directly by MMTVehicleBody) --
var smoothed_throttle: float = 0.0  ## Current smoothed throttle value [0, 1].
var smoothed_brake: float = 0.0     ## Current smoothed brake value [0, 1].

## The throttle ceiling injected by the TCS component. Defaults to 1.0 (no limit).
var tcs_throttle_limit: float = 1.0

# Internal state for the ECU-limited throttle.
var _ecu_limited_throttle: float = 0.0

## Called every physics frame from MMTVehicleBody._physics_process.
## raw_throttle: The raw driver throttle input [0, 1].
## raw_brake:    The raw driver brake input [0, 1].
## dt:           The physics time step.
func process_input(raw_throttle: float, raw_brake: float, dt: float) -> void:
	# -- Layer 1: Simulate driver limb inertia --
	var target_throttle = raw_throttle
	if target_throttle > smoothed_throttle:
		smoothed_throttle = min(smoothed_throttle + throttle_rise_rate * dt, target_throttle)
	else:
		smoothed_throttle = max(smoothed_throttle - throttle_fall_rate * dt, target_throttle)

	var target_brake = raw_brake
	if target_brake > smoothed_brake:
		smoothed_brake = min(smoothed_brake + brake_rise_rate * dt, target_brake)
	else:
		smoothed_brake = max(smoothed_brake - brake_fall_rate * dt, target_brake)

	# -- Layer 2: ECU Torque Rate Limiting --
	if enable_torque_rate_limit:
		if smoothed_throttle > _ecu_limited_throttle:
			_ecu_limited_throttle = min(_ecu_limited_throttle + torque_rate_limit * dt, smoothed_throttle)
		else:
			# When releasing the throttle, no rate limit is needed; it should be immediate.
			_ecu_limited_throttle = smoothed_throttle
	else:
		_ecu_limited_throttle = smoothed_throttle

	# -- Layer 3: TCS Throttle Ceiling --
	# `tcs_throttle_limit` is written by MMTTCSComponent each frame.
	smoothed_throttle = min(_ecu_limited_throttle, tcs_throttle_limit)

func get_debug_info() -> Dictionary:
	return {
		"smoothed_throttle": smoothed_throttle,
		"smoothed_brake": smoothed_brake,
		"tcs_limit": tcs_throttle_limit,
		"ecu_limited_throttle": _ecu_limited_throttle,
	}
