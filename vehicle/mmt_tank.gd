# res://vehicle/mmt_tank.gd
extends RigidBody3D
class_name MMTTankBody

@export_category("Vehicle Features")
@export var auto_hold: bool = true
@export var invert_steer_in_reverse: bool = false

@export_category("Drivetrain")
@export var engine: MMTEngineComponent
@export var gearbox: MMTGearboxComponent
@export var track_diff: MMTClutchBrakeDifferential
@export var left_track: MMTTrackComponent
@export var right_track: MMTTrackComponent

@export_category("Driver Aids")
@export var input_filter: MMTTankInputFilter

@export_category("Physics Sub-stepping")
@export_range(1, 10) var physics_substeps: int = 4

@export_category("Assist & Tuning")
@export var climb_assist_enabled: bool = true
@export_range(0.0, 3.0) var climb_assist_strength: float = 1.25
@export_range(0.0, 1.0) var climb_assist_speed_threshold: float = 1.5
@export_range(0.0, 1.0) var climb_assist_throttle_min: float = 0.15

var _active_input: MMTVehicleInputState = MMTVehicleInputState.new()
var _force_components: Array[Node] = []

# Final processed vehicle controls after filtering and assists.
var _active_intent: float = 0.0  # Player's directional intent (-1 for reverse, 1 for forward).
var _throttle_input: float = 0.0 # Final throttle value applied to the engine (0 to 1).
var _steer_input: float    = 0.0 # Final steering value (-1 for left, 1 for right).
var _brake_input: float    = 0.0 # Final brake value (0 to 1).

func set_controller_input(input_state: MMTVehicleInputState) -> void:
	_active_input = input_state

func _ready() -> void:
	# Configure rigidbody damping properties for more stable physics.
	linear_damp_mode  = RigidBody3D.DAMP_MODE_REPLACE
	linear_damp       = 0.0
	angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	angular_damp      = 2.0

	# Ensure a physics material is present to eliminate friction at the body level.
	# Track friction is handled by the track components themselves.
	if physics_material_override == null:
		physics_material_override = PhysicsMaterial.new()
	physics_material_override.friction = 0.0

	_register_components(self)

# Recursively find all nodes that contribute to physics calculations.
func _register_components(node: Node) -> void:
	for child in node.get_children():
		if child.has_method("MacroUpdateRaycasts"):
			_force_components.append(child)
		if child.get_child_count() > 0:
			_register_components(child)

func _physics_process(delta: float) -> void:
	var inp := _active_input
	var forward_speed := -transform.basis.z.dot(linear_velocity)

	if gearbox:
		if inp.shift_up_pulse:          gearbox.ShiftUp()
		if inp.shift_down_pulse:        gearbox.ShiftDown()
		if inp.toggle_auto_shift_pulse: gearbox.IsAutomatic = not gearbox.IsAutomatic
	inp.consume_pulses()

	var raw_actual_throttle: float = 0.0
	var raw_actual_brake: float    = inp.brake
	var raw_intent: float          = inp.throttle_forward - inp.throttle_back
	var steer_abs: float           = abs(inp.steer_axis)

	if gearbox and gearbox.IsAutomatic and gearbox.AutoReverse:
		# In automatic mode with auto-reverse, pressing the throttle for the
		# opposite direction of travel intuitively acts as a brake.
		if inp.throttle_forward > 0.05:
			if forward_speed < -1.0: # Moving backward, so forward throttle is brake.
				raw_actual_brake = max(raw_actual_brake, inp.throttle_forward)
			else: # Moving forward or stationary, so it's throttle.
				raw_actual_throttle = inp.throttle_forward
		elif inp.throttle_back > 0.05:
			if forward_speed > 1.0: # Moving forward, so back throttle is brake.
				raw_actual_brake = max(raw_actual_brake, inp.throttle_back)
			else: # Moving backward or stationary, so it's reverse throttle.
				raw_actual_throttle = inp.throttle_back
		else:
			# Auto-hold logic to prevent rolling when stationary.
			if auto_hold and abs(forward_speed) < 0.5 and steer_abs < 0.05:
				raw_actual_brake = max(raw_actual_brake, 1.0)
	else:
		# In manual mode, controls are direct: forward is throttle, back is brake.
		raw_actual_throttle = inp.throttle_forward
		raw_actual_brake = max(raw_actual_brake, inp.throttle_back)
		if auto_hold and raw_intent == 0 and steer_abs < 0.05 and abs(forward_speed) < 0.5:
			raw_actual_brake = max(raw_actual_brake, 1.0)

	var raw_steer = inp.steer_axis
	if invert_steer_in_reverse and forward_speed < -0.5 and gearbox and gearbox.CurrentGearIndex == 0:
		raw_steer = -raw_steer

	var eff_throttle = raw_actual_throttle
	var eff_brake    = raw_actual_brake
	var eff_steer    = raw_steer

	if input_filter:
		input_filter.process_input(raw_actual_throttle, raw_actual_brake, raw_steer, delta)
		eff_throttle = input_filter.smoothed_throttle
		eff_brake    = input_filter.smoothed_brake
		eff_steer    = input_filter.smoothed_steer

	_active_intent  = raw_intent
	_throttle_input = eff_throttle
	_steer_input    = eff_steer
	_brake_input    = eff_brake

	# Climb Assist: Apply extra power on inclines at low speed.
	if climb_assist_enabled and engine:
		var world_up = Vector3.UP
		var hull_up = transform.basis.y.normalized()
		# tilt_dot is 1.0 on flat ground and decreases as the nose points up.
		var tilt_dot = hull_up.dot(world_up)
		var slope_factor = clamp(1.0 - tilt_dot, 0.0, 1.0)
		
		# Only apply assist at low speeds to prevent accidental activation.
		var is_at_low_speed = abs(forward_speed) < climb_assist_speed_threshold
		
		if is_at_low_speed and _throttle_input > climb_assist_throttle_min and slope_factor > 0.02:
			# The assist scales non-linearly with the slope for a more natural feel.
			var assist_multiplier = 1.0 + slope_factor * (climb_assist_strength - 1.0)
			# Clamp the maximum assist to prevent sudden wheel slip and loss of control.
			assist_multiplier = clamp(assist_multiplier, 1.0, climb_assist_strength)
			# Pass the boosted throttle value to the engine component.
			engine.Throttle = min(1.0, _throttle_input * assist_multiplier)
		else:
			engine.Throttle = _throttle_input
	else:
		if engine:
			engine.Throttle = _throttle_input

	if track_diff: track_diff.CurrentSteer = -eff_steer

func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	var macro_dt := state.step
	var micro_dt := macro_dt / float(physics_substeps)

	for comp in _force_components:
		comp.MacroUpdateRaycasts(state)

	var accumulated_gyro_torque := Vector3.ZERO
	var forward_speed := -transform.basis.z.dot(linear_velocity)

	for step in range(physics_substeps):
		if engine:
			if gearbox:
				gearbox.UpdateShiftLogic(
					engine.CurrentRpm,
					_active_intent,
					_throttle_input,
					forward_speed,
					micro_dt,
					abs(_steer_input)
				)
			engine.ProcessDrivetrain(micro_dt)

		if left_track: left_track.ProcessTrackPhysics(micro_dt, _brake_input)
		if right_track: right_track.ProcessTrackPhysics(micro_dt, _brake_input)

		for comp in _force_components:
			comp.MicroCalculateForces(state, micro_dt)

		# Gyroscopic forces are accumulated over all substeps but applied only once.
		if step == physics_substeps - 1:
			for comp in _force_components:
				var gyro_torque = comp.get("GyroscopicTorque")
				if gyro_torque != null: accumulated_gyro_torque += gyro_torque as Vector3

	for comp in _force_components:
		comp.ApplyAccumulatedForces(state, physics_substeps)

	if accumulated_gyro_torque.length_squared() > 0.001:
		state.apply_torque(accumulated_gyro_torque)

func get_debug_info() -> Dictionary:
	return {
		"throttle_input": _throttle_input,
		"steer_input": _steer_input,
		"brake_input": _brake_input
	}
