# res://vehicle/mmt_turboshaft_component.gd
extends Node
class_name MMTTurboshaftComponent

@export_category("Connections")
@export var output_node: Node

@export_category("Turboshaft Specs")
@export var target_rpm: float = 6000.0
@export var max_torque: float = 600.0
@export var engine_inertia: float = 1.5
@export var internal_drag: float = 15.0

## Engine state switch (0=Off, 1=Idle, 2=Flight).
@export_enum("Off:0", "Idle:1", "Flight:2") var engine_state: int = 2

var current_rpm: float = 0.0
var _governor_throttle: float = 0.0

# The drivetrain simulation is a two-pass process.
# This function handles both passes for the engine node.
func process_drivetrain(dt: float) -> void:
	# Pass 1: Get RPM feedback from the downstream node (e.g., transmission).
	var feedback_rpm = current_rpm
	if output_node and output_node.has_method("get_feedback_rpm"):
		feedback_rpm = output_node.get_feedback_rpm(current_rpm, dt)
	current_rpm = max(feedback_rpm, 0.0)

	# A simple proportional governor to maintain the target RPM.
	var rpm_target = 0.0
	if engine_state == 1: # Idle
		rpm_target = target_rpm * 0.6
	elif engine_state == 2: # Flight
		rpm_target = target_rpm
	
	var rpm_error = rpm_target - current_rpm
	if rpm_error > 0:
		# Increase fuel flow (throttle) if RPM drops.
		_governor_throttle = clamp(rpm_error / 200.0, 0.0, 1.0)
	else:
		_governor_throttle = 0.0

	var out_torque = (max_torque * _governor_throttle) - internal_drag
	# Apply engine braking, but cap it to prevent excessive negative torque during autorotation.
	out_torque = max(out_torque, -internal_drag * 2.0)

	# Pass 2: Push the calculated torque down to the next node in the drivetrain.
	if output_node and output_node.has_method("push_drive_torque"):
		output_node.push_drive_torque(out_torque, engine_inertia, dt)

func get_debug_info() -> Dictionary:
	var net_torque = (max_torque * _governor_throttle) - internal_drag
	net_torque = max(net_torque, -internal_drag * 2.0)
	
	return {
		"rpm": current_rpm,
		"target_rpm": target_rpm,
		"governor": _governor_throttle,
		"torque": net_torque
	}
