# res://vehicle/helicopter/mmt_heli_transmission.gd
extends MMTDrivetrainNodeTEMP
class_name MMTHeliTransmissionComponent

@export_category("Connections")
@export var main_rotor: MMTRotorComponent
@export var tail_rotor: MMTRotorComponent

@export_category("Gearing")
## Main gear ratio. For every 1 revolution of the engine, the main rotor turns 1/main_gear_ratio revolutions.
@export var main_gear_ratio: float = 12.7
## Tail gear ratio. e.g., if the engine is at 6000 RPM and the tail rotor needs 2000 RPM, this should be set to 3.0.
@export var tail_gear_ratio: float = 3.0

func get_feedback_rpm(upstream_rpm: float, dt: float) -> float:
	# MMT Physics: Due to the massive inertia of the main rotor, its equivalent RPM 
	# (rotor RPM * gear ratio) is used as the single source of truth for the entire drivetrain's feedback RPM.
	if main_rotor:
		return main_rotor.rotor_rpm * main_gear_ratio
	return 0.0

func push_drive_torque(in_torque: float, in_inertia: float, dt: float) -> void:
	var main_drag := main_rotor.aero_drag_torque_magnitude if main_rotor else 0.0
	var tail_drag := tail_rotor.aero_drag_torque_magnitude if tail_rotor else 0.0
	var main_rpm  := main_rotor.rotor_rpm if main_rotor else 0.0
	var tail_rpm  := tail_rotor.rotor_rpm if tail_rotor else 0.0

	# 1. Calculate Drag Demand: The torque required to counteract the current drag of the rotors,
	#    with the value referred back to the engine shaft (divided by gear ratio).
	var main_demand = main_drag / maxf(main_gear_ratio, 1.0)
	var tail_demand = tail_drag / maxf(tail_gear_ratio, 1.0)
	var total_drag_load = main_demand + tail_demand

	# 2. Calculate Excess Torque: The remaining torque from the engine available for acceleration.
	var excess_torque = in_torque - total_drag_load

	# 3. Calculate Equivalent Inertia: The inertia of each rotor as "seen" by the engine.
	#    Physics law: Inertia through a gearbox is I_eq = I_rotor / (GearRatio^2).
	var main_eq_inertia = (main_rotor.rotor_inertia / (main_gear_ratio ** 2)) if main_rotor else 0.0
	var tail_eq_inertia = (tail_rotor.rotor_inertia / (tail_gear_ratio ** 2)) if tail_rotor else 0.0
	var total_eq_inertia = main_eq_inertia + tail_eq_inertia

	# 4. Distribute Acceleration Torque: Allocate the excess torque based on the proportion
	#    of each component's equivalent inertia to ensure they accelerate together.
	var main_accel_share = 0.5
	var tail_accel_share = 0.5
	if total_eq_inertia > 0.001:
		main_accel_share = main_eq_inertia / total_eq_inertia
		tail_accel_share = tail_eq_inertia / total_eq_inertia

	# 5. Torsional Spring Sync: Since the rotors are separate physics bodies, they can
	#    desynchronize. This logic applies a corrective torque to simulate a rigid connection.
	var sync_torque = 0.0
	if main_rotor and tail_rotor:
		var eq_main_rpm = main_rpm * main_gear_ratio
		var eq_tail_rpm = tail_rpm * tail_gear_ratio
		var rpm_err = eq_main_rpm - eq_tail_rpm
		# Using the tail rotor's equivalent inertia as a stiffness factor provides a strong
		# but stable correction, preventing numerical instability.
		sync_torque = rpm_err * tail_eq_inertia * 10.0 

	# 6. Calculate Final Torque for each rotor:
	#    (Drag Demand + Acceleration Share +/- Sync Torque) * Gear Ratio
	var final_main_torque = (main_demand + excess_torque * main_accel_share - sync_torque) * main_gear_ratio
	var final_tail_torque = (tail_demand + excess_torque * tail_accel_share + sync_torque) * tail_gear_ratio

	# 7. Distribute Upstream Inertia: Pass down the engine's inertia, scaled appropriately for each rotor.
	var main_in_inertia = in_inertia * main_accel_share * (main_gear_ratio ** 2)
	var tail_in_inertia = in_inertia * tail_accel_share * (tail_gear_ratio ** 2)

	if main_rotor:
		main_rotor.push_drive_torque(final_main_torque, main_in_inertia, dt)
	if tail_rotor:
		tail_rotor.push_drive_torque(final_tail_torque, tail_in_inertia, dt)

func get_debug_info() -> Dictionary:
	var mr_rpm = main_rotor.rotor_rpm if main_rotor else 0.0
	var tr_rpm = tail_rotor.rotor_rpm if tail_rotor else 0.0
	return {
		"main_rotor_rpm" : mr_rpm,
		"tail_rotor_rpm" : tr_rpm,
		"main_gear_ratio": main_gear_ratio,
		"tail_gear_ratio": tail_gear_ratio,
	}
