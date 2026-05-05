# res://vehicle/mmt_tcs_component.gd
extends Node
class_name MMTTCSComponent

## =====================================================================
## MMT Traction Control System (TCS) Component
##
## Responsibility: Monitors the longitudinal slip ratio of the driven wheels.
## If the slip exceeds a threshold, it injects a `throttle_limit` into the
## MMTInputFilterComponent to reduce effective throttle and prevent wheel spin.
##
## Core Algorithm:
##   slip_ratio = (wheel_surface_speed - vehicle_speed_at_wheel) / max(vehicle_speed_at_wheel, min_speed)
##   When slip_ratio > slip_threshold, the throttle_limit is tightened.
##   When slip_ratio falls back, the throttle_limit is slowly released.
##
## Design: A purely computational node. It reads wheel states and writes a
## limit signal to the InputFilter. It is an optional component; without it,
## the vehicle operates without TCS.
## =====================================================================

@export_category("TCS Settings")
@export var enabled: bool = true
## The maximum allowed longitudinal slip ratio before the TCS intervenes.
## 0.10 to 0.15 is a typical range for modern sedans on dry tarmac.
@export_range(0.0, 0.5) var slip_threshold: float = 0.12
## The rate at which the throttle is reduced during intervention (in 1.0/s).
## Higher values result in more aggressive intervention.
@export var intervention_rate: float = 3.5
## The rate at which the throttle is restored after slip is controlled (in 1.0/s).
## Setting this too high can cause oscillation.
@export var recovery_rate: float = 0.8
## The minimum vehicle speed (m/s) below which TCS is inactive.
## This prevents division by zero and overly aggressive intervention at launch.
@export var min_speed_threshold: float = 0.5

@export_category("Connections")
## The input filter to which the TCS will write the `tcs_throttle_limit`.
@export var input_filter: MMTInputFilterComponent
## The list of driven wheels to monitor (e.g., front wheels for a FWD car).
@export var driven_wheels: Array[MMTWheelComponent] = []

# Public state for debugging purposes.
var is_active: bool = false
var current_slip_ratio: float = 0.0
var _throttle_limit: float = 1.0

func process_tcs(dt: float) -> void:
	if not enabled or not input_filter:
		if input_filter:
			input_filter.tcs_throttle_limit = 1.0
		return

	var max_slip = 0.0
	var all_speeds_too_low = true

	for wheel in driven_wheels:
		if not wheel or not wheel.is_grounded:
			continue

		# Get the true local longitudinal velocity of the wheel's contact patch.
		var vehicle_speed_at_wheel = wheel.wheel_long_vel

		# Don't intervene at very low speeds to allow for initial wheel grip during launch.
		if abs(vehicle_speed_at_wheel) < min_speed_threshold:
			continue
			
		all_speeds_too_low = false

		var wheel_surface_speed = wheel.spin_vel * wheel.wheel_radius
		# This precise slip ratio calculation eliminates geometric errors from Ackermann steering and body yaw.
		var slip = (wheel_surface_speed - vehicle_speed_at_wheel) / max(abs(vehicle_speed_at_wheel), min_speed_threshold)
		max_slip = max(max_slip, slip)

	# If all driven wheels are below the minimum speed, recover the throttle and exit.
	if all_speeds_too_low:
		_throttle_limit = move_toward(_throttle_limit, 1.0, recovery_rate * dt)
		input_filter.tcs_throttle_limit = _throttle_limit
		is_active = false
		current_slip_ratio = 0.0
		return

	current_slip_ratio = max_slip

	# Proportional controller: tighten the throttle limit when the slip exceeds the threshold.
	if max_slip > slip_threshold:
		is_active = true
		var excess = max_slip - slip_threshold
		var tighten_amount = intervention_rate * (1.0 + excess * 4.0) * dt
		_throttle_limit = max(_throttle_limit - tighten_amount, 0.05) 
	else:
		is_active = false
		_throttle_limit = min(_throttle_limit + recovery_rate * dt, 1.0)

	input_filter.tcs_throttle_limit = _throttle_limit

func get_debug_info() -> Dictionary:
	return {
		"tcs_enabled": enabled,
		"tcs_active": is_active,
		"slip_ratio": current_slip_ratio,
		"slip_threshold": slip_threshold,
		"throttle_limit": _throttle_limit,
	}
