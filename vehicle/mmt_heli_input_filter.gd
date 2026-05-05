extends Node
class_name MMTHeliInputFilterComponent

#region Exports
@export_category("Tactical Fly-By-Wire (FBW)")
@export var enable_altitude_hold: bool = true

@export_group("Manual Override")
@export var col_spool_up_speed: float = 3.0
@export var col_spool_down_speed: float = 5.0
@export var ground_suction: bool = true

@export_group("Approach & Auto-Flare")
@export var auto_flare_enabled: bool = true
@export var flare_safety_alt: float = 8.0
@export var flare_brake_multiplier: float = 1.8

@export_group("Radar Altimeter & Smart Landing")
@export var radar_ray_length: float = 75.0
@export var radar_offset: float = 1.2
@export var max_braking_g: float = 1.5
@export var safe_touchdown_vel: float = 2.0
@export_range(0.8, 1.0) var recovery_threat_threshold: float = 0.95
## Maximum descent speed during the assisted landing mode.
@export var max_assisted_descent_vel: float = 4.0

@export_group("Auto-Brake & Hover")
@export var hover_base_collective: float = 0.65
@export var alt_vel_p_gain: float = 0.35
@export var alt_vel_d_gain: float = 0.15
@export_range(1.0, 5.0) var braking_aggression: float = 3.5
@export var max_climb_rate: float = 20.0
@export var max_descent_rate: float = 35.0

@export_category("Attitude & Stability Augmentation (SCAS)")
@export var max_pitch_deg: float = 25.0
@export var max_roll_deg: float = 25.0
@export var input_agility: float = 12.0
@export var att_p_gain: float = 3.5
@export var att_d_gain: float = 0.8
@export var max_sas_cyclic: float = 0.85

@export_group("Ground Proximity & Auto Hover")
@export var enable_auto_hover: bool = true
@export var hover_engage_speed: float = 12.0
@export var tail_strike_protection: bool = true
@export var vel_p_gain: float = 0.08
@export var vel_i_gain: float = 0.02
@export var enable_translating_tendency_comp: bool = true

@export_category("Yaw Control System")
@export var max_yaw_rate: float = 2.0
@export var yaw_p_gain: float = 0.8
@export var yaw_i_gain: float = 0.3
## Allows for negative tail rotor pitch, enabling more authoritative right (clockwise) yaw.
@export var min_tail_collective: float = -0.4
@export var max_tail_collective: float = 1.0
## Simulates the slower response of foot pedals compared to a joystick, smoothing the yaw input.
@export var pedal_smooth_speed: float = 2.5
#endregion

# --- Flight Control State Machine ---
enum AltMode {
	MANUAL_OVERRIDE,
	ARRESTING_VELOCITY,
	ALT_HOLD,
	ASSISTED_LANDING
}
var _alt_mode: int = AltMode.ALT_HOLD

# --- Smoothed Inputs ---
var _smoothed_pitch: float = 0.0
var _smoothed_roll: float = 0.0
var _smoothed_yaw: float = 0.0

# --- Final Control Outputs ---
var _final_pitch: float = 0.0
var _final_roll: float = 0.0
var _final_col: float = 0.0
var final_tail_collective: float = 0.0

# --- PID Integrals & Internal State ---
var auto_tail_base: float = 0.0
var _drift_integral := Vector2.ZERO
var _yaw_integral: float = 0.0

# --- Debug Info ---
var _dbg_target_alt: float = 0.0
var _dbg_alt_status: String = ""
var _dbg_hover_status: String = ""
var _dbg_tt_roll_ff: float = 0.0
var _dbg_impact_threat: float = 0.0
var _dbg_radar_alt: float = -1.0
var _dbg_radar_start: Vector3 = Vector3.ZERO
var _dbg_radar_end: Vector3 = Vector3.ZERO
var _dbg_radar_hit: bool = false


func process_inputs(
	raw_col: float, raw_pitch: float, raw_roll: float, raw_yaw: float,
	main_torque: float, heli: RigidBody3D, dt: float
) -> void:

	# Smooth cyclic inputs for responsive control.
	_smoothed_pitch = move_toward(_smoothed_pitch, raw_pitch, input_agility * dt)
	_smoothed_roll  = move_toward(_smoothed_roll,  raw_roll,  input_agility * dt)
	# Smooth yaw input separately for a heavier, more deliberate pedal feel.
	_smoothed_yaw   = move_toward(_smoothed_yaw,   raw_yaw,   pedal_smooth_speed * dt)

	if not heli: return

	var basis = heli.global_transform.basis
	var local_vel = basis.inverse() * heli.linear_velocity
	var local_ang_vel = basis.inverse() * heli.angular_velocity

	var pitch_rad = asin(clampf(-basis.z.y, -1.0, 1.0))
	var roll_rad  = asin(clampf(basis.x.y, -1.0, 1.0))
	var current_alt = heli.global_position.y
	var current_vy = heli.linear_velocity.y
	var speed_mag = Vector2(local_vel.x, local_vel.z).length()
	
	var is_neutral_stick = abs(_smoothed_pitch) < 0.02 and abs(_smoothed_roll) < 0.02

	# ====================================================================
	# 0. Flight Phase Evaluation
	# ====================================================================
	var is_flaring: bool = false
	var flare_blend: float = 0.0
	
	# Flare is triggered if enabled, stick is neutral, and radar detects ground proximity.
	if auto_flare_enabled and is_neutral_stick and _dbg_radar_alt < flare_safety_alt:
		if speed_mag > 3.0:
			is_flaring = true
			flare_blend = clampf((speed_mag - 3.0) / 8.0, 0.0, 1.0)
	
	# --- Radar Altimeter Raycast ---
	var space_state := heli.get_world_3d().direct_space_state
	var start_pos := heli.global_position
	var end_pos := start_pos + Vector3.DOWN * radar_ray_length
	
	_dbg_radar_start = start_pos
	
	var query := PhysicsRayQueryParameters3D.create(
		heli.global_position,
		heli.global_position + Vector3.DOWN * radar_ray_length,
		1, # Default collision layer
		[heli.get_rid()] # Exclude the helicopter itself
	)
	var result := space_state.intersect_ray(query)

	if result:
		_dbg_radar_alt = maxf(start_pos.y - result.position.y - radar_offset, 0.0)
		_dbg_radar_end = result.position
		_dbg_radar_hit = true
	else:
		_dbg_radar_alt = maxf(current_alt - radar_offset, 0.0)
		_dbg_radar_end = end_pos
		_dbg_radar_hit = false

	# ====================================================================
	# 1. Intent-Driven Collective Control
	# ====================================================================
	if enable_altitude_hold:
		# --- State transition logic ---
		if _alt_mode != AltMode.ASSISTED_LANDING:
			# Standard transition logic when not in assisted landing mode.
			if abs(raw_col) > 0.05:
				_alt_mode = AltMode.MANUAL_OVERRIDE
			elif _alt_mode == AltMode.MANUAL_OVERRIDE:
				if abs(current_vy) > 1.5: _alt_mode = AltMode.ARRESTING_VELOCITY
				else:
					_alt_mode = AltMode.ALT_HOLD
					_dbg_target_alt = current_alt
		else:
			# In assisted landing mode, only a positive collective input can override it.
			if raw_col > 0.1:
				_alt_mode = AltMode.MANUAL_OVERRIDE

		match _alt_mode:
			AltMode.MANUAL_OVERRIDE:
				_dbg_target_alt = current_alt
				if raw_col > 0:
					_dbg_alt_status = "MANUAL CLIMB"
					_final_col = move_toward(_final_col, 1.0, col_spool_up_speed * raw_col * dt)
					_dbg_impact_threat = 0.0
				else:
					_dbg_alt_status = "MANUAL DESCENT"
					_final_col = move_toward(_final_col, 0.0, col_spool_down_speed * abs(raw_col) * dt)
					
					# Crash threat assessment
					var g = float(ProjectSettings.get_setting("physics/3d/default_gravity"))
					var max_decel = (max_braking_g - 1.0) * g
					if current_vy < -0.5 and _dbg_radar_alt > 0.1 and max_decel > 0.1:
						var required_decel = (current_vy * current_vy - safe_touchdown_vel * safe_touchdown_vel) / (2.0 * _dbg_radar_alt)
						_dbg_impact_threat = clampf(required_decel / max_decel, 0.0, 2.0)
						
						# Smart recovery point: switch to assisted landing if impact is imminent.
						if _dbg_impact_threat > recovery_threat_threshold:
							_alt_mode = AltMode.ASSISTED_LANDING
					else:
						_dbg_impact_threat = 0.0

			AltMode.ASSISTED_LANDING:
				_dbg_alt_status = "ASSISTED LANDING"
				_dbg_target_alt = current_alt
				_dbg_impact_threat = 0.0 # Threat is cleared once recovery is engaged.
				
				# 1. Dynamically calculate target descent velocity.
				#    Above 10m, target a faster descent. Linearly decrease to safe touchdown velocity as the helicopter nears the ground.
				var target_vy = -lerpf(
					safe_touchdown_vel,
					max_assisted_descent_vel,
					clampf(_dbg_radar_alt / 10.0, 0.0, 1.0)
				)
				
				# 2. Use a PD controller to track the target descent velocity.
				var vy_err = target_vy - current_vy
				_final_col = clampf(hover_base_collective + (vy_err * alt_vel_p_gain) - (current_vy * alt_vel_d_gain), 0.0, 1.0)
				
				# 3. Integrate ground suction logic for the final touchdown.
				if ground_suction and _dbg_radar_alt < 1.0:
					if current_vy > -safe_touchdown_vel:
						_final_col = 0.0 # Safe touchdown, cut collective.
						_dbg_alt_status = "LANDING COMPLETE"
					else:
						# Velocity is still too high, add a bit of collective to cushion the landing.
						_final_col = clampf(_final_col + 0.1, 0.0, 1.0)

			AltMode.ARRESTING_VELOCITY:
				_dbg_target_alt = current_alt
				_dbg_alt_status = "ARRESTING VERTICAL VEL"
				_dbg_impact_threat = 0.0
				var vy_err = 0.0 - current_vy
				_final_col = clampf(hover_base_collective + (vy_err * alt_vel_p_gain), 0.0, 1.0)
				if abs(current_vy) < 0.5:
					_alt_mode = AltMode.ALT_HOLD; _dbg_target_alt = current_alt

			AltMode.ALT_HOLD:
				_dbg_impact_threat = 0.0
				var dynamic_target_alt = _dbg_target_alt
				
				if is_flaring:
					dynamic_target_alt = _dbg_target_alt + (flare_safety_alt * flare_blend)
					_dbg_alt_status = "AUTO-FLARE"

				var alt_err = dynamic_target_alt - current_alt
				var optimal_speed = sqrt(2.0 * braking_aggression * abs(alt_err))
				var target_vy = minf(optimal_speed, max_climb_rate) if alt_err > 0 else maxf(-optimal_speed, -max_descent_rate)
				var base_col = hover_base_collective
				
				if current_vy < -4.0 and target_vy > current_vy: 
					base_col += 0.3
				
				# CORE LOGIC: Prevent ground suction from activating while flaring.
				# Ground suction will only engage after the flare is complete (is_flaring is false).
				if ground_suction and _dbg_radar_alt < 1.0 and not is_flaring:
					if current_vy > -safe_touchdown_vel:
						base_col = 0.0;
						_dbg_alt_status = "GROUND EFFECT LOCK"
					else:
						_dbg_alt_status = "GROUND CUSHION"
				else:
					if not is_flaring: 
						_dbg_alt_status = "ALTITUDE HOLD"
						
				var vy_err = target_vy - current_vy
				_final_col = clampf(base_col + (vy_err * alt_vel_p_gain) - (current_vy * alt_vel_d_gain), 0.0, 1.0)
	else:
		_dbg_alt_status = "MANUAL COLLECTIVE"
		_dbg_target_alt = current_alt
		if raw_col > 0: _final_col = move_toward(_final_col, 1.0, col_spool_up_speed * raw_col * dt)
		elif raw_col < 0: _final_col = move_toward(_final_col, 0.0, col_spool_down_speed * abs(raw_col) * dt)

	# ====================================================================
	# 2. Tail Rotor System
	# ====================================================================
	_process_tail_rotor(_smoothed_yaw, main_torque, heli, local_ang_vel.y, dt)

	# ====================================================================
	# 3. Horizontal Flight Control (SCAS & Approach Flare)
	# ====================================================================
	var target_pitch = 0.0
	var target_roll  = 0.0

	if enable_auto_hover and is_neutral_stick:
		_dbg_tt_roll_ff = 0.0
		if enable_translating_tendency_comp and heli.tail_rotor:
			var tail_arm = maxf(abs(heli.to_local(heli.tail_rotor.global_position).z - heli.center_of_mass.z), 0.1)
			_dbg_tt_roll_ff = asin(clampf((main_torque / tail_arm) / (heli.mass * 9.8), -0.2, 0.2))

		if is_flaring:
			var active_vel_p = vel_p_gain * lerpf(1.0, flare_brake_multiplier, flare_blend)
			_drift_integral.x = clampf(_drift_integral.x + local_vel.x * dt, -0.15, 0.15)
			_drift_integral.y = clampf(_drift_integral.y + local_vel.z * dt, -0.15, 0.15)
			target_roll  = _dbg_tt_roll_ff + (local_vel.x * active_vel_p) + (_drift_integral.x * vel_i_gain)
			target_pitch = (-local_vel.z * active_vel_p) + (-_drift_integral.y * vel_i_gain)
			_dbg_hover_status = "AUTO-FLARE"

		elif speed_mag > hover_engage_speed:
			_drift_integral = Vector2.ZERO
			target_roll = _dbg_tt_roll_ff
			target_pitch = 0.0
			_dbg_hover_status = "CRUISE"
		else:
			var hover_blend = clampf((1.0 - (speed_mag / hover_engage_speed)) * 1.5, 0.0, 1.0)
			_drift_integral.x = clampf(_drift_integral.x + local_vel.x * dt, -0.15, 0.15)
			_drift_integral.y = clampf(_drift_integral.y + local_vel.z * dt, -0.15, 0.15)
			target_roll  = _dbg_tt_roll_ff + (local_vel.x * vel_p_gain * hover_blend) + (_drift_integral.x * vel_i_gain)
			target_pitch = (-local_vel.z * vel_p_gain * hover_blend) + (-_drift_integral.y * vel_i_gain)
			_dbg_hover_status = "STABLE HOVER" if speed_mag < 0.5 else "AUTO-DECELERATION"

		if tail_strike_protection:
			var radar_alt = maxf(0.0, current_alt - 1.0)
			if radar_alt < 10.0:
				var safe_pitch_deg = lerpf(2.0, max_pitch_deg, radar_alt / 10.0)
				target_pitch = minf(target_pitch, deg_to_rad(safe_pitch_deg))

	else:
		_drift_integral = Vector2.ZERO
		_dbg_hover_status = "MANUAL CYCLIC"
		target_pitch = -_smoothed_pitch * deg_to_rad(max_pitch_deg)
		target_roll  = -_smoothed_roll  * deg_to_rad(max_roll_deg)

	# ====================================================================
	# 4. Attitude Control Loop (PD Controller)
	# ====================================================================
	var p_cmd = -((target_pitch - pitch_rad) * att_p_gain) + (local_ang_vel.x * att_d_gain)
	var r_cmd = -((target_roll - roll_rad) * att_p_gain) + (local_ang_vel.z * att_d_gain)

	_final_pitch = clampf(p_cmd, -max_sas_cyclic, max_sas_cyclic)
	_final_roll  = clampf(r_cmd, -max_sas_cyclic, max_sas_cyclic)

func _process_tail_rotor(yaw_input: float, main_torque: float, heli: RigidBody3D, local_yaw_rate: float, dt: float) -> void:
	if not (heli.main_rotor and heli.tail_rotor): return
	var tail_r = heli.tail_rotor
	var arm = maxf(abs(heli.to_local(tail_r.global_position).z - heli.center_of_mass.z), 0.1)

	var rpm_factor = maxf((tail_r.rotor_rpm / maxf(tail_r.reference_hover_rpm, 1.0)) ** 2, 0.1)
	auto_tail_base = (main_torque / arm) / maxf(tail_r.max_lift_force * rpm_factor, 1.0)

	# Apply an expo curve to the yaw input for a less sensitive center.
	# This creates a curve where small inputs are dampened, while full input still provides maximum authority.
	var shaped_yaw = signf(yaw_input) * (yaw_input * yaw_input)

	var target_yaw_rate = -shaped_yaw * max_yaw_rate
	var yaw_err = target_yaw_rate - local_yaw_rate

	if abs(yaw_input) < 0.05: _yaw_integral = clampf(_yaw_integral + yaw_err * dt, -0.2, 0.2)
	else: _yaw_integral = 0.0

	var yaw_cmd = (yaw_err * yaw_p_gain) + (_yaw_integral * yaw_i_gain)
	
	final_tail_collective = clampf(auto_tail_base + yaw_cmd, min_tail_collective, max_tail_collective)

func apply_to_rotors(main_rotor: MMTRotorComponent, tail_rotor: MMTRotorComponent) -> void:
	if main_rotor:
		main_rotor.current_collective   = _final_col
		main_rotor.current_cyclic_pitch = _final_pitch
		main_rotor.current_cyclic_roll  = _final_roll
	if tail_rotor:
		tail_rotor.current_collective = final_tail_collective

func get_debug_info() -> Dictionary:
	# Add full radar raycast data to the returned dictionary for debugging.
	return {
		"dbg_target_alt": _dbg_target_alt,
		"dbg_alt_status": _dbg_alt_status,
		"dbg_hover_status": _dbg_hover_status,
		"dbg_tt_roll_ff": _dbg_tt_roll_ff,
		"dbg_radar_alt": _dbg_radar_alt,
		"dbg_impact_threat": _dbg_impact_threat,
		"dbg_radar_start": _dbg_radar_start,
		"dbg_radar_end": _dbg_radar_end,
		"dbg_radar_hit": _dbg_radar_hit
	}
