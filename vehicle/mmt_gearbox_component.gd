# res://vehicle/mmt_gearbox_component.gd
extends Node
class_name MMTGearboxComponentTEMP

@export_category("Connections")
@export var output_node: Node

@export_category("Gearbox Type")
@export var is_automatic: bool = true
@export var auto_reverse: bool = true
@export var use_fluid_coupling: bool = false

@export_category("Engine Sync (Crucial for Manual/Clutch)")
# These values must match the connected EngineComponent for accurate calculations.
@export var engine_idle_rpm: float = 800.0
@export var engine_max_rpm: float = 6000.0

@export_category("Gearbox Params")
@export var gear_ratios: Array[float] = [-4.73, 0.0, 4.73, 2.73, 1.71, 1.13, 0.81]
@export var final_drive_ratio: float = 5.7

@export_category("Auto Shifting")
@export var shift_up_rpm: float = 1800.0
@export var shift_down_rpm: float = 850.0
@export var shift_duration: float = 0.6
@export var kickdown_up_rpm: float = 1950.0
@export var kickdown_down_rpm: float = 1100.0

@export_category("Smart TCU Logic")
## Prevents upshifting under heavy load (e.g., climbing), ideal for trucks/tanks.
@export var enable_heavy_load_logic: bool = false
@export var shift_cooldown: float = 1.0
@export var inhibit_upshift_while_steering: bool = false
@export var steer_inhibit_threshold: float = 0.15
## Prevents shift hunting: the expected RPM after an upshift must be this much higher than the downshift point.
@export var expected_rpm_margin: float = 200.0

var current_gear_index: int = 1
var _target_gear_index: int = 1
var shift_timer: float = 0.0
var clutch_engagement: float = 1.0
var _current_tc_multiplier: float = 1.0
var _last_throttle_intent: float = 0.0
var _post_shift_timer: float = 0.0
var _last_forward_speed: float = 0.0 # Used to calculate acceleration

func shift_up() -> void:
	if current_gear_index < gear_ratios.size() - 1 and shift_timer <= 0.0:
		_shift_to(current_gear_index + 1)

func shift_down() -> void:
	if current_gear_index > 0 and shift_timer <= 0.0:
		_shift_to(current_gear_index - 1)

func shift_to_gear(target_gear: int) -> void:
	if target_gear >= 0 and target_gear < gear_ratios.size() and shift_timer <= 0.0:
		_shift_to(target_gear)

func _shift_to(target_gear: int) -> void:
	if target_gear != current_gear_index:
		_target_gear_index = target_gear
		shift_timer = shift_duration

func get_current_ratio() -> float:
	var idx = _target_gear_index if shift_timer > 0.0 else current_gear_index
	if idx >= 0 and idx < gear_ratios.size():
		return gear_ratios[idx] * final_drive_ratio
	return 0.0

func update_shift_logic(engine_rpm: float, throttle_intent: float, forward_speed: float, dt: float, steer_intent: float = 0.0) -> void:
	_last_throttle_intent = abs(throttle_intent)
	
	var accel = (forward_speed - _last_forward_speed) / dt if dt > 0.0 else 0.0
	_last_forward_speed = forward_speed

	if _post_shift_timer > 0.0:
		_post_shift_timer -= dt

	if shift_timer > 0.0:
		shift_timer -= dt
		var progress = 1.0 - shift_timer / shift_duration
		if progress < 0.5:
			clutch_engagement = lerp(1.0, 0.0, progress * 2.0)
		else:
			if current_gear_index != _target_gear_index:
				current_gear_index = _target_gear_index
				_post_shift_timer = shift_cooldown
			clutch_engagement = lerp(0.0, 1.0, pow((progress - 0.5) * 2.0, 2.0))
		return

	clutch_engagement = 1.0
	_target_gear_index = current_gear_index
	if not is_automatic: return

	# Initial take-off logic.
	var is_pressing_forward = throttle_intent > 0.1
	var is_pressing_backward = throttle_intent < -0.1

	if abs(forward_speed) < 1.0:
		if is_pressing_forward and current_gear_index <= 1:
			shift_to_gear(2) # Gear index 1 is Neutral, so shift to index 2 (physical 1st gear).
			return
		elif is_pressing_backward and current_gear_index >= 1 and auto_reverse:
			shift_to_gear(0) # Shift to reverse gear.
			return

	# --- Smart TCU Shifting Logic ---
	# Only apply auto-shifting logic in physical 1st gear or higher and when not already shifting.
	if current_gear_index >= 2 and _post_shift_timer <= 0.0:
		var dynamic_up = shift_up_rpm
		var dynamic_down = shift_down_rpm
		
		# Apply more aggressive shift points under heavy throttle (kickdown).
		if _last_throttle_intent > 0.7:
			dynamic_up = kickdown_up_rpm
			dynamic_down = kickdown_down_rpm

		var is_steering_hard = inhibit_upshift_while_steering and abs(steer_intent) > steer_inhibit_threshold
		
		# --- Engine Redline Protection ---
		# Force an upshift if the engine is about to blow, ignoring other logic.
		var is_redlining = engine_rpm > (engine_max_rpm * 0.98)

		var can_upshift_safely = true
		if current_gear_index < gear_ratios.size() - 1 and not is_redlining:
			var current_ratio = abs(gear_ratios[current_gear_index])
			var next_ratio = abs(gear_ratios[current_gear_index + 1])
			
			if current_ratio > 0.01:
				var expected_rpm = engine_rpm * (next_ratio / current_ratio)
				
				# 1. Basic anti-hunt: Prevent upshift if the resulting RPM would be too low.
				if expected_rpm < (dynamic_down + expected_rpm_margin):
					can_upshift_safely = false
					
				# 2. Heavy load logic: Don't upshift at full throttle with low acceleration (e.g., climbing a hill).
				# The acceleration threshold is tuned for heavy vehicles.
				if enable_heavy_load_logic and accel < 0.2 and _last_throttle_intent > 0.8:
					can_upshift_safely = false

		# Override safety checks if redlining to prevent engine damage.
		if is_redlining:
			can_upshift_safely = true

		# --- Final Decision ---
		# Upshift if RPM is high enough, throttle is applied, and the shift is deemed safe.
		if engine_rpm > dynamic_up and _last_throttle_intent > 0.1:
			if not is_steering_hard and can_upshift_safely:
				shift_up()
		# Downshift if RPM is too low, but with checks to avoid unwanted behavior.
		elif engine_rpm < dynamic_down:
			# Add throttle check to prevent premature downshifting when coasting.
			# Also, don't downshift if we are redlining (which can happen in rare cases).
			if (_last_throttle_intent > 0.1 or engine_rpm < 1100.0) and not is_redlining:
				# Don't shift down from physical 1st gear into Neutral automatically.
				if current_gear_index > 2:
					shift_down()

func get_feedback_rpm(upstream_rpm: float, dt: float) -> float:
	var out_rpm = output_node.get_feedback_rpm(upstream_rpm, dt) if output_node and output_node.has_method("get_feedback_rpm") else 0.0
	var ratio = get_current_ratio()
	var mechanical_rpm = abs(out_rpm * ratio)
	
	if clutch_engagement >= 0.99:
		if use_fluid_coupling:
			# ... (Torque converter logic would be here)
			return mechanical_rpm
		else: # Direct clutch
			return mechanical_rpm

	# When clutch is disengaged, engine RPM moves towards a target based on throttle.
	var free_target = engine_idle_rpm + (engine_max_rpm - engine_idle_rpm) * _last_throttle_intent
	var free_rpm = move_toward(upstream_rpm, free_target, (engine_max_rpm * 0.8) * dt)
	return lerp(free_rpm, mechanical_rpm, clutch_engagement)

func push_drive_torque(in_torque: float, in_inertia: float, dt: float) -> void:
	var ratio = get_current_ratio()
	var out_torque: float
	
	if use_fluid_coupling:
		# Engine braking is reduced through a fluid coupling.
		out_torque = in_torque * _current_tc_multiplier * ratio * clutch_engagement if in_torque > 0 else in_torque * 0.15 * ratio * clutch_engagement
	else:
		out_torque = in_torque * ratio * clutch_engagement
		
	var out_inertia = in_inertia * (ratio * ratio) * clutch_engagement
	
	if output_node and output_node.has_method("push_drive_torque"):
		output_node.push_drive_torque(out_torque, out_inertia, dt)

func get_debug_info() -> Dictionary:
	return {
		"current_gear": current_gear_index,
		"current_ratio": get_current_ratio(),
		"is_shifting": shift_timer > 0.0,
		"clutch": clutch_engagement,
		"tc_multiplier": _current_tc_multiplier,
	}
