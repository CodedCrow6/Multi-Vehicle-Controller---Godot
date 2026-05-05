# res://vehicle/mmt_sedan.gd
extends RigidBody3D
class_name MMTVehicleBody

@export_category("Vehicle Features")
@export var auto_hold:   bool = true

@export_category("Drivetrain Links")
@export var engine:      MMTEngineComponentTEMP
@export var gearbox:     MMTGearboxComponentTEMP

@export_category("Driver Aids")
@export var input_filter: MMTInputFilterComponent
@export var tcs:          MMTTCSComponent
@export var steering:     MMTSteeringComponent

@export_category("Wheel References")
@export var wheel_fl:    MMTWheelComponent
@export var wheel_fr:    MMTWheelComponent
@export var wheel_rl:    MMTWheelComponent
@export var wheel_rr:    MMTWheelComponent

@export_category("Vehicle Specs")
@export var wheelbase:          float = 2.6
@export var track_width:        float = 1.42
@export var brake_bias_front:   float = 0.7
@export_range(0.0, 1.0) var ackermann_factor: float = 0.5

@export_category("Aerodynamics")
@export var frontal_area:       float = 2.2
@export var drag_coefficient:   float = 0.35
@export var air_density:        float = 1.225

@export_category("Stability Aids")
@export var yaw_damping_coefficient: float = 300.0
@export var yaw_damping_min_speed:   float = 3.0

# --- Internal State ---
var _force_components: Array[MMTForceComponentTEMP] = []

# The active input state, injected by a controller via set_controller_input().
# Defaults to a new, zeroed-out instance to ensure the vehicle is safely
# stationary if no controller is present.
var _active_input: MMTVehicleInputState = MMTVehicleInputState.new()

# --- Engine & Initialization ---
func _ready() -> void:
	linear_damp_mode  = RigidBody3D.DAMP_MODE_REPLACE
	linear_damp       = 0.0
	angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	angular_damp      = 0.0

	if physics_material_override == null:
		physics_material_override = PhysicsMaterial.new()
	physics_material_override.friction = 0.0

	_register_components(self)

func _register_components(node: Node) -> void:
	for child in node.get_children():
		if child is MMTForceComponentTEMP:
			_force_components.append(child)
		_register_components(child)

# --- Public API for Controllers ---

# Called by a controller (e.g., MMTBaseController.possess) to inject the shared
# input state object. The controller writes to this object, and the vehicle reads
# from it each physics frame, avoiding extra signals or function calls.
func set_controller_input(input_state: MMTVehicleInputState) -> void:
	_active_input = input_state

# Exposes the vehicle's runtime state for use by AI controllers or a HUD.
func get_vehicle_state() -> Dictionary:
	return {
		"forward_speed": -transform.basis.z.dot(linear_velocity),
		"speed_kmh":     linear_velocity.length() * 3.6,
		"engine_rpm":    engine.current_rpm if engine else 0.0,
		"gear_index":    gearbox.current_gear_index if gearbox else 0,
		"is_grounded":   _any_wheel_grounded(),
	}

func _any_wheel_grounded() -> bool:
	for w in [wheel_fl, wheel_fr, wheel_rl, wheel_rr]:
		if w and w.is_grounded:
			return true
	return false

# --- Physics Main Loop ---
# This function only reads from _active_input and does not call any Input.* methods.
func _physics_process(delta: float) -> void:
	var inp := _active_input

	# --- 1. Handle pulse events (gear shifting) ---
	if gearbox:
		if inp.shift_up_pulse:          gearbox.shift_up()
		if inp.shift_down_pulse:        gearbox.shift_down()
		if inp.toggle_auto_shift_pulse:
			gearbox.is_automatic = not gearbox.is_automatic
	# Pulses must be consumed to prevent re-triggering on the next frame.
	inp.consume_pulses()

	var forward_speed = -transform.basis.z.dot(linear_velocity)

	# --- 2. Smart brake/reverse logic ---
	# This section determines whether throttle input should accelerate, brake, or reverse.
	var raw_throttle_intent: float = 0.0
	var raw_brake_intent:    float = inp.brake

	if gearbox and gearbox.is_automatic and gearbox.auto_reverse:
		if inp.throttle_forward > 0:
			# If moving backward, "throttle forward" input acts as a brake.
			if forward_speed < -0.2:
				raw_brake_intent = max(raw_brake_intent, inp.throttle_forward)
			else:
				raw_throttle_intent = inp.throttle_forward
		elif inp.throttle_back > 0:
			# If moving forward, "throttle back" input acts as a brake.
			if forward_speed > 0.05:
				raw_brake_intent = max(raw_brake_intent, inp.throttle_back)
			else:
				# If stationary or moving backward, "throttle back" engages reverse.
				raw_throttle_intent = -inp.throttle_back
		else:
			# Auto-hold engages brakes at very low speeds to prevent creeping.
			if auto_hold and abs(forward_speed) < 0.5:
				raw_brake_intent = 1.0
	else:
		# Manual or non-reversing automatic gearbox logic.
		raw_throttle_intent = inp.throttle_forward
		raw_brake_intent    = max(inp.brake, inp.throttle_back)
		if auto_hold and inp.throttle_forward == 0 and inp.throttle_back == 0 \
				and abs(forward_speed) < 0.5:
			raw_brake_intent = 1.0

	# --- 3. Input filtering & Traction Control System (TCS) ---
	if tcs:
		tcs.process_tcs(delta)

	var final_throttle: float
	var final_brake:    float

	if input_filter:
		input_filter.process_input(abs(raw_throttle_intent), raw_brake_intent, delta)
		final_throttle = input_filter.smoothed_throttle * sign(raw_throttle_intent)
		final_brake    = input_filter.smoothed_brake
	else:
		final_throttle = raw_throttle_intent
		final_brake    = raw_brake_intent

	# --- 4. Steering smoothing ---
	if steering:
		steering.process_steering(inp.steer_axis, forward_speed, delta)

	var final_steer_rad: float = steering.current_steer_rad \
		if steering else inp.steer_axis * deg_to_rad(35.0)

	# --- 5. Ackermann steering calculation ---
	# Calculates different steering angles for the inner and outer wheels
	# to minimize tire scrub during turns.
	if abs(final_steer_rad) < 0.0001:
		if wheel_fl: wheel_fl.steer_angle = 0.0
		if wheel_fr: wheel_fr.steer_angle = 0.0
	else:
		var abs_rad    = abs(final_steer_rad)
		var steer_sign = sign(final_steer_rad)
		var turn_radius    = wheelbase / max(tan(abs_rad), 0.0001)
		var half_track_ack = (track_width / 2.0) * ackermann_factor
		var angle_inner    = atan(wheelbase / (turn_radius - half_track_ack))
		var angle_outer    = atan(wheelbase / (turn_radius + half_track_ack))

		if steer_sign > 0: # Turning right
			if wheel_fl: wheel_fl.steer_angle =  angle_inner
			if wheel_fr: wheel_fr.steer_angle =  angle_outer
		else: # Turning left
			if wheel_fl: wheel_fl.steer_angle = -angle_outer
			if wheel_fr: wheel_fr.steer_angle = -angle_inner

	# --- 6. Distribute brake torque ---
	if wheel_fl: wheel_fl.brake_input = final_brake * brake_bias_front
	if wheel_fr: wheel_fr.brake_input = final_brake * brake_bias_front
	if wheel_rl: wheel_rl.brake_input = final_brake * (1.0 - brake_bias_front)
	if wheel_rr: wheel_rr.brake_input = final_brake * (1.0 - brake_bias_front)

	# --- 7. Drivetrain simulation ---
	if engine:
		engine.throttle = abs(final_throttle)
	if gearbox:
		gearbox.update_shift_logic(engine.current_rpm, final_throttle, forward_speed, delta)
	if engine:
		engine.process_drivetrain(delta)

func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	# Apply forces from all registered MMTForceComponentTEMP nodes.
	for comp in _force_components:
		comp.apply_custom_forces(state, state.step)

	# Apply gyroscopic torque from all wheels.
	var total_gyro_torque = Vector3.ZERO
	for wheel in [wheel_fl, wheel_fr, wheel_rl, wheel_rr]:
		if wheel:
			total_gyro_torque += wheel.gyroscopic_torque
	if total_gyro_torque.length_squared() > 0.001:
		state.apply_torque(total_gyro_torque)

	# Apply aerodynamic drag.
	var velocity = state.linear_velocity
	var speed_sq = velocity.length_squared()
	if speed_sq > 0.5:
		var aero_coeff      = 0.5 * air_density * drag_coefficient * frontal_area
		var aero_drag_force = -velocity.normalized() * (aero_coeff * speed_sq)
		state.apply_central_force(aero_drag_force)

	# Apply yaw damping for high-speed stability.
	var forward_speed_abs = abs(-state.transform.basis.z.dot(velocity))
	if forward_speed_abs > yaw_damping_min_speed:
		var speed_factor  = clamp((forward_speed_abs - yaw_damping_min_speed) / 27.0, 0.0, 1.0)
		var yaw_axis      = state.transform.basis.y
		var yaw_rate      = state.angular_velocity.dot(yaw_axis)
		var yaw_damp_torq = -yaw_axis * yaw_rate * yaw_damping_coefficient * speed_factor
		state.apply_torque(yaw_damp_torq)
