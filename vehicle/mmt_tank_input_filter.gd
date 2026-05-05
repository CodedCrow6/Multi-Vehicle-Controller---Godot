# res://vehicle/mmt_tank_input_filter.gd
extends Node
class_name MMTTankInputFilter

## A universal input filter for vehicles.
## It handles input smoothing for both wheeled cars (with ECU/TCS simulation)
## and tracked tanks (with physical lever simulation).

enum VehicleType { CAR_WHEELED, TANK_TRACKED }

@export var vehicle_type: VehicleType = VehicleType.TANK_TRACKED

@export_category("Throttle / Engine")
@export var throttle_rise_rate: float = 2.5
@export var throttle_fall_rate: float = 4.0
@export var enable_ecu_torque_limit: bool = false
@export var ecu_torque_rate_limit: float = 1.5

@export_category("Brakes")
@export var brake_rise_rate: float = 4.0
@export var brake_fall_rate: float = 6.0

@export_category("Steering (Tank Levers)")
## Only effective in TANK_TRACKED mode.
## For wheeled cars, use the MMTSteeringComponent instead.
@export var steer_rise_rate: float = 3.0
@export var steer_fall_rate: float = 5.0

# --- Output State ---
var smoothed_throttle: float = 0.0
var smoothed_brake:    float = 0.0
var smoothed_steer:    float = 0.0  # Used for tanks only.

# --- Internal State (ECU) ---
var tcs_throttle_limit: float = 1.0
var _ecured_throttle:   float = 0.0

func process_input(raw_throttle: float, raw_brake: float, raw_steer: float, dt: float) -> void:
	# Smooth throttle and brake inputs for all vehicle types.
	if raw_throttle > smoothed_throttle:
		smoothed_throttle = min(smoothed_throttle + throttle_rise_rate * dt, raw_throttle)
	else:
		smoothed_throttle = max(smoothed_throttle - throttle_fall_rate * dt, raw_throttle)

	if raw_brake > smoothed_brake:
		smoothed_brake = min(smoothed_brake + brake_rise_rate * dt, raw_brake)
	else:
		smoothed_brake = max(smoothed_brake - brake_fall_rate * dt, raw_brake)

	# Car-specific ECU & TCS simulation.
	if vehicle_type == VehicleType.CAR_WHEELED:
		if enable_ecu_torque_limit and smoothed_throttle > _ecured_throttle:
			_ecured_throttle = min(_ecured_throttle + ecu_torque_rate_limit * dt, smoothed_throttle)
		else:
			_ecured_throttle = smoothed_throttle
		smoothed_throttle = min(_ecured_throttle, tcs_throttle_limit)
	
	# Tank-specific steering lever smoothing.
	if vehicle_type == VehicleType.TANK_TRACKED:
		if raw_steer > smoothed_steer:
			smoothed_steer = min(smoothed_steer + steer_rise_rate * dt, raw_steer)
		elif raw_steer < smoothed_steer:
			smoothed_steer = max(smoothed_steer - steer_fall_rate * dt, raw_steer)

func get_debug_info() -> Dictionary:
	return {
		"eff_throttle": smoothed_throttle,
		"eff_brake": smoothed_brake,
		"eff_steer": smoothed_steer if vehicle_type == VehicleType.TANK_TRACKED else 0.0
	}
