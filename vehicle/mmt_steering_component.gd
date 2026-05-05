# res://vehicle/mmt_steering_component.gd
extends Node
class_name MMTSteeringComponent

## =====================================================================
## MMT Steering Component
##
## Responsibility: Smooths stepped digital steering inputs to simulate
## driver arm inertia and implements Speed-Sensitive Steering.
##
## Core Algorithm:
##   1. Rate Limiting: `current_angle` moves towards a target at `steer_rate_deg_s`.
##   2. Speed Sensitivity: `effective_max = max_steer / (1 + speed_sensitivity * |v|)`.
##   3. Auto-Centering: When there is no input, the wheel returns to 0° at `return_rate_deg_s`.
##
## Design: A purely computational node. It reads vehicle speed and exposes
## the final `current_steer_rad` for the MMTVehicleBody to use in steering
## calculations. It does not apply forces directly.
## =====================================================================

@export_category("Steering Geometry")
## The physical maximum steering angle of the wheels, in degrees.
@export var max_steer_angle_deg: float = 35.0

@export_category("Rate Limits (Driver Hand Inertia)")
## The speed at which the steering wheel turns towards the target angle (deg/s).
## 110 deg/s simulates a normal driver taking ~0.32s to go from center to full lock.
@export var steer_rate_deg_s: float = 110.0
## The speed at which the steering wheel automatically returns to center (deg/s).
## This is typically faster than `steer_rate` to simulate the self-centering force.
@export var return_rate_deg_s: float = 160.0

@export_category("Speed-Sensitive Steering (Power Steering)")
## The sensitivity factor for speed-sensitive steering (unit: 1/(m/s)).
## A value of 0.1 is recommended. At 100 km/h (27.7 m/s), the effective max angle
## becomes: 35 / (1 + 0.1 * 27.7) ≈ 9.2 degrees. This simulates the reduced
## effective wheel angle at high speeds in real cars.
@export var speed_sensitivity: float = 0.1

# -- Smoothed output signal (read directly by MMTVehicleBody) --
## The current smoothed steering angle in radians, ready for Ackermann calculation.
var current_steer_rad: float = 0.0

# Internal state
var _current_steer_deg: float = 0.0
var effective_max_deg: float = 35.0   ## The current effective max angle for debugging.

## Called every physics frame from MMTVehicleBody._physics_process.
## raw_axis:      The raw steering input axis [-1, 1]. Positive is left, matching get_axis("right", "left").
## forward_speed: The vehicle's forward speed (m/s) for speed sensitivity calculation.
## dt:            The physics time step.
func process_steering(raw_axis: float, forward_speed: float, dt: float) -> void:
	# Layer 1: Speed Sensitivity - Calculate the effective maximum steering angle.
	# The higher the speed, the smaller the effective lock angle.
	effective_max_deg = max_steer_angle_deg / (1.0 + speed_sensitivity * abs(forward_speed))

	# Layer 2: Calculate Target Angle.
	# `raw_axis * effective_max_deg` represents the driver's intended steering angle.
	var target_deg = raw_axis * effective_max_deg

	# Layer 3: Rate Limiting (Simulating driver's arm inertia).
	# Use different rates for active steering input versus auto-centering.
	var is_returning = (abs(raw_axis) < 0.01)
	var rate = return_rate_deg_s if is_returning else steer_rate_deg_s

	_current_steer_deg = move_toward(_current_steer_deg, target_deg, rate * dt)

	# Convert to radians for external use.
	current_steer_rad = deg_to_rad(_current_steer_deg)

func get_debug_info() -> Dictionary:
	return {
		"steer_deg":        _current_steer_deg,
		"steer_rad":        current_steer_rad,
		"effective_max":    effective_max_deg,
		"max_steer":        max_steer_angle_deg,
	}
