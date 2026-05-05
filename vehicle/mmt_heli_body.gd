# res://vehicle/mmt_heli_body.gd
extends RigidBody3D
class_name MMTHeliBody

@export_category("Components")
@export var turboshaft   : MMTTurboshaftComponent
@export var transmission : MMTHeliTransmissionComponent
@export var main_rotor   : MMTRotorComponent
@export var tail_rotor   : MMTRotorComponent
@export var input_mixer  : MMTHeliInputFilterComponent

@export_category("Physics Overrides (Leave empty to use collision bounds)")
@export var enable_custom_com: bool = true
@export var com_node: MMTCoMComponent 
@export var custom_com_offset: Vector3 = Vector3(0.0, 1.245, 0.0)
@export var enable_custom_inertia: bool = false
@export var custom_inertia: Vector3 = Vector3(0.0, 0.0, 0.0)

@export_category("Aerodynamics & Damping")
@export var fuselage_drag_coeff   : float = 0.35
@export var yaw_damping_coeff     : float = 600.0
@export var base_pitch_roll_damp  : float = 100.0
# Additional aerodynamic damping from rotor rotation. This is the physical
# source of the helicopter's self-stabilizing (weathervane) effect.
@export var rotor_aero_damp_scale : float = 800.0
@export var fin_yaw_stiffness     : float = 200.0
@export var gyro_effect_scale     : float = 0.15

var _force_components : Array[MMTForceComponentTEMP] = []
var _active_input     : MMTHeliInputState = MMTHeliInputState.new()

var _dbg_drag_force   : Vector3 = Vector3.ZERO
var _dbg_pr_damp      : Vector3 = Vector3.ZERO
var _dbg_yaw_damp     : Vector3 = Vector3.ZERO

func set_controller_input(input_state: RefCounted) -> void:
	_active_input = input_state as MMTHeliInputState if input_state is MMTHeliInputState \
		else MMTHeliInputState.new()

func _ready() -> void:
	can_sleep    = false
	sleeping     = false
	linear_damp_mode  = RigidBody3D.DAMP_MODE_REPLACE
	linear_damp       = 0.0
	angular_damp_mode = RigidBody3D.DAMP_MODE_REPLACE
	angular_damp      = 0.0
	_register_force_components(self)

	if enable_custom_com:
		center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
		
		# Prioritize using the visual CoM node if available.
		if com_node:
			# Convert to the rigidbody's local coordinates to set the center of mass.
			center_of_mass = to_local(com_node.global_position)
		# Fallback for compatibility with older setups.
		elif main_rotor:
			var local_rotor_pos = to_local(main_rotor.global_position)
			center_of_mass = Vector3(local_rotor_pos.x + custom_com_offset.x, custom_com_offset.y, local_rotor_pos.z + custom_com_offset.z)
		else:
			center_of_mass = custom_com_offset

func _register_force_components(node: Node) -> void:
	for child in node.get_children():
		if child is MMTForceComponentTEMP:
			_force_components.append(child as MMTForceComponentTEMP)
		_register_force_components(child)

func _physics_process(delta: float) -> void:
	var inp := _active_input

	if turboshaft:
		turboshaft.engine_state = 2 if inp.engine_run else 0

	if input_mixer and main_rotor:
		input_mixer.process_inputs(
			inp.collective_intent, inp.cyclic_pitch_intent,
			inp.cyclic_roll_intent, inp.yaw_pedal_intent,
			main_rotor.aero_drag_torque_magnitude, self, delta
		)
		input_mixer.apply_to_rotors(main_rotor, tail_rotor)

	if turboshaft:
		turboshaft.process_drivetrain(delta)

func _integrate_forces(state: PhysicsDirectBodyState3D) -> void:
	for comp in _force_components:
		comp.apply_custom_forces(state, state.step)

	var vel       : Vector3 = state.linear_velocity
	var speed     : float   = vel.length()
	var body_basis: Basis   = state.transform.basis
	var av        : Vector3 = state.angular_velocity

	# Fuselage drag
	_dbg_drag_force = Vector3.ZERO
	if speed > 0.2:
		_dbg_drag_force = -vel.normalized() * (speed * speed * fuselage_drag_coeff)
		state.apply_central_force(_dbg_drag_force)

	# Dynamic Damping: The aircraft's damping characteristics are determined by the main rotor speed.
	var rotor_factor = 0.0
	if main_rotor:
		rotor_factor = clampf(abs(main_rotor.rotor_rpm) / maxf(main_rotor.reference_hover_rpm, 1.0), 0.0, 1.2)
	
	var current_pr_damp = base_pitch_roll_damp + (rotor_aero_damp_scale * rotor_factor * rotor_factor)

	var pitch_rate : float = av.dot(body_basis.x)
	var roll_rate  : float = av.dot(body_basis.z)
	_dbg_pr_damp = -(body_basis.x * pitch_rate + body_basis.z * roll_rate) * current_pr_damp
	state.apply_torque(_dbg_pr_damp)

	var yaw_rate   : float   = av.dot(body_basis.y)
	var forward_speed : float = maxf(vel.dot(-body_basis.z), 0.0)
	var fwd_factor    : float = clampf(forward_speed / 25.0, 0.0, 1.0)
	_dbg_yaw_damp = -body_basis.y * yaw_rate * (yaw_damping_coeff * (0.2 + 0.8 * fwd_factor))
	state.apply_torque(_dbg_yaw_damp)

	# Vertical fin stabilization effect at speed
	if speed > 2.0:
		var side_vel   : Vector3 = vel - body_basis.z * vel.dot(body_basis.z)
		var fin_torque : Vector3 = -body_basis.y * side_vel.dot(body_basis.x) * fin_yaw_stiffness * fwd_factor
		state.apply_torque(fin_torque)

	# Gyroscopic precession effect from the main rotor
	if main_rotor and abs(main_rotor.spin_vel) > 1.0:
		var spin_axis   : Vector3 = body_basis.y * (main_rotor.spin_vel * gyro_effect_scale)
		var gyro_torque : Vector3 = spin_axis.cross(av) * main_rotor.rotor_inertia
		state.apply_torque(gyro_torque * 0.5)
