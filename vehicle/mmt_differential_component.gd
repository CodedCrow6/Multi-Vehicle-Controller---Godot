# res://vehicle/mmt_differential_component.gd
extends MMTDrivetrainNodeTEMP
class_name MMTDifferentialComponent

@export_category("Connections")
@export var output_left: Node
@export var output_right: Node

@export_category("Specs")
@export var is_driven: bool = true
## A factor from 0.0 to 1.0 that controls how much torque is transferred
## from the faster wheel to the slower wheel to counteract slip.
@export_range(0.0, 1.0) var limited_slip_factor: float = 0.0

var _cached_rpm_left: float = 0.0
var _cached_rpm_right: float = 0.0

func get_feedback_rpm(upstream_rpm: float, dt: float) -> float:
	if not is_driven: return 0.0
	
	_cached_rpm_left = output_left.get_feedback_rpm(upstream_rpm, dt) if output_left and output_left.has_method("get_feedback_rpm") else 0.0
	_cached_rpm_right = output_right.get_feedback_rpm(upstream_rpm, dt) if output_right and output_right.has_method("get_feedback_rpm") else 0.0
	
	# The feedback RPM of a differential is the average of its two outputs.
	return (_cached_rpm_left + _cached_rpm_right) / 2.0

func push_drive_torque(in_torque: float, in_inertia: float, dt: float) -> void:
	if not is_driven: return
	
	var base_torque = in_torque * 0.5
	var rpm_diff = _cached_rpm_left - _cached_rpm_right
	var lsd_transfer = rpm_diff * limited_slip_factor * 2.0
	
	if output_left and output_left.has_method("push_drive_torque"):
		output_left.push_drive_torque(base_torque - lsd_transfer, in_inertia * 0.5, dt)
	if output_right and output_right.has_method("push_drive_torque"):
		output_right.push_drive_torque(base_torque + lsd_transfer, in_inertia * 0.5, dt)

func get_debug_info() -> Dictionary:
	return {
		"rpm_left": _cached_rpm_left,
		"rpm_right": _cached_rpm_right,
		"ls_factor": limited_slip_factor
	}
