# res://vehicle/mmt_rotor_component.gd
extends MMTForceComponentTEMP
class_name MMTRotorComponent

enum RotorType { MAIN, TAIL }

@export_category("Rotor Specs")
@export var rotor_type: RotorType = RotorType.MAIN
@export var rotor_radius: float = 4.1
@export var rotor_inertia: float = 40.0
## Defines the spin direction. +1.0 for counter-clockwise (viewed from top), -1.0 for clockwise.
@export var spin_direction: float = 1.0

@export_category("Aerodynamics")
@export var lift_coefficient: float = 1.38
@export var cyclic_lag_rate: float = 12.0

## Reference RPM at hover, used to normalize lift and drag calculations.
@export var reference_hover_rpm: float = 450.0
@export var max_lift_force: float = 28000.0

## Base profile drag torque (Nm) at reference RPM with zero collective.
@export var profile_drag_torque: float = 300.0
## Additional drag torque (Nm) at reference RPM and full collective (1.0).
@export var induced_drag_torque: float = 1800.0


# --- Control inputs (written by InputFilter) ---------------------------------
var current_collective: float = 0.0
var current_cyclic_pitch: float = 0.0
var current_cyclic_roll: float = 0.0

# --- Internal physics state --------------------------------------------------
var rotor_rpm: float = 0.0
var spin_vel: float = 0.0           # Current angular velocity in rad/s (signed).
var drive_torque: float = 0.0
var drivetrain_inertia: float = 0.0 # Equivalent inertia from the connected drivetrain.

## [Read-only] The magnitude of the aerodynamic drag torque generated in the current frame.
var aero_drag_torque_magnitude: float = 0.0
## [Read-only] The lift vector applied to the parent body in world coordinates for the current frame.
var lift_force_world: Vector3 = Vector3.ZERO

var _actual_tilt_x: float = 0.0
var _actual_tilt_z: float = 0.0

var _parent_body: RigidBody3D
var _local_transform_cache: Transform3D
var _cache_initialized: bool = false

func _ready() -> void:
	var p = get_parent()
	while p:
		if p is RigidBody3D:
			_parent_body = p
			break
		p = p.get_parent()

func _ensure_cache_initialized(state: PhysicsDirectBodyState3D) -> void:
	if _cache_initialized:
		return
	# Cache the component's local transform relative to the RigidBody.
	# This remains constant after the first physics frame.
	_local_transform_cache = state.transform.affine_inverse() * global_transform
	_cache_initialized = true

# --- Drivetrain Interface ----------------------------------------------------

func get_feedback_rpm(_upstream_rpm: float, _dt: float) -> float:
	return rotor_rpm

func push_drive_torque(in_torque: float, in_inertia: float, _dt: float) -> void:
	drive_torque = in_torque
	drivetrain_inertia = in_inertia

# --- Core Physics ------------------------------------------------------------

func apply_custom_forces(state: PhysicsDirectBodyState3D, dt: float) -> void:
	if not _parent_body:
		return
	_ensure_cache_initialized(state)

	# 1. Get rotor hub position and body orientation.
	var global_xform: Transform3D = state.transform * _local_transform_cache
	var hub_pos: Vector3 = global_xform.origin
	
	# CRITICAL: Use the body's basis directly. This prevents issues from incorrect
	# node rotations in the editor and ensures forces are applied correctly.
	var body_basis: Basis = state.transform.basis
	var up_dir: Vector3 = body_basis.y
	var forward_dir: Vector3 = -body_basis.z
	var right_dir: Vector3 = body_basis.x

	# 2. Integrate rotor angular velocity.
	var omega = spin_vel
	var drag_rpm_ratio = rotor_rpm / max(reference_hover_rpm, 1.0)
	var dynamic_pressure_factor = drag_rpm_ratio * drag_rpm_ratio

	var active_drag_torque_nominal = profile_drag_torque + induced_drag_torque * abs(current_collective)
	aero_drag_torque_magnitude = active_drag_torque_nominal * dynamic_pressure_factor
	var aero_drag_signed = -sign(omega) * aero_drag_torque_magnitude

	var net_torque = drive_torque * spin_direction + aero_drag_signed
	var total_inertia = rotor_inertia + drivetrain_inertia

	if total_inertia > 0.01:
		spin_vel += (net_torque / total_inertia) * dt

	# Prevent perpetual slow spinning when there is no drive.
	if drive_torque < 1.0 and abs(spin_vel) < 0.5:
		spin_vel = 0.0

	rotor_rpm = abs(spin_vel) * 9.5493 # rad/s to RPM conversion

	# 3. Apply reaction torque to the body (main rotor only).
	if rotor_type == RotorType.MAIN:
		var reaction_sign := -spin_direction
		state.apply_torque(up_dir * (reaction_sign * aero_drag_torque_magnitude))

	# 4. Calculate cyclic pitch tilt with smoothing (main rotor only).
	if rotor_type == RotorType.MAIN:
		var target_tilt_x := current_cyclic_pitch * 0.20
		var target_tilt_z := current_cyclic_roll * 0.18
		_actual_tilt_x = lerpf(_actual_tilt_x, target_tilt_x, cyclic_lag_rate * dt)
		_actual_tilt_z = lerpf(_actual_tilt_z, target_tilt_z, cyclic_lag_rate * dt)

	# 5. Determine lift direction based on rotor type.
	var lift_dir: Vector3
	match rotor_type:
		RotorType.MAIN:
			# Lift is primarily upwards relative to the body, modified by cyclic tilt.
			lift_dir = (
				up_dir
				+ forward_dir * _actual_tilt_x
				+ right_dir * _actual_tilt_z
			).normalized()

		RotorType.TAIL:
			# CRITICAL for stability: Tail rotor force is applied purely along the body's
			# right-vector. This prevents it from inducing any pitching or rolling moments.
			lift_dir = right_dir * spin_direction

	# 6. Calculate final lift magnitude.
	var rpm_ratio = rotor_rpm / reference_hover_rpm
	var rpm_factor = rpm_ratio * rpm_ratio

	var base_lift: float = rpm_factor * current_collective * max_lift_force

	# Simulate lift loss from vertical airflow through the rotor (vortex ring state precursor).
	var hub_vel = state.linear_velocity
	var axial_flow = hub_vel.dot(lift_dir)
	var induced_loss = clamp(axial_flow * 12.0, 0.0, base_lift * 0.5)
	var final_lift = max(0.0, base_lift - induced_loss)

	lift_force_world = lift_dir * final_lift

	# 7. Apply the calculated force at the correct position.
	if final_lift > 1.0:
		var force_offset = hub_pos - state.transform.origin
		
		if rotor_type == RotorType.TAIL:
			var local_pos = _local_transform_cache.origin
			# To ensure the tail rotor only creates yaw torque, we virtually align its
			# force application point with the body's center of mass on the X and Y axes.
			# This leaves only the Z-axis lever arm, producing a pure yawing moment.
			local_pos.y = _parent_body.center_of_mass.y
			local_pos.x = _parent_body.center_of_mass.x
			
			# Convert the virtual local position back to a world-space offset.
			var virtual_hub_global = state.transform * local_pos
			force_offset = virtual_hub_global - state.transform.origin

		state.apply_force(lift_force_world, force_offset)

func get_debug_info() -> Dictionary:
	return {
		"type": "MAIN" if rotor_type == RotorType.MAIN else "TAIL",
		"rpm": rotor_rpm,
		"collective": current_collective,
		"drive_torque": drive_torque,
		"drag_torque": aero_drag_torque_magnitude,
		"lift_n": lift_force_world.length(),
		"spin_dir": spin_direction,
	}
