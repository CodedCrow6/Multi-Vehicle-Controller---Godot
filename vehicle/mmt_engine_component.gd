# res://vehicle/mmt_engine_component.gd
extends Node
class_name MMTEngineComponentTEMP

@export_category("Connections")
@export var output_node: Node ## Typically connects to a Gearbox or Rotor node.

@export_category("Engine Params")
@export var max_rpm: float = 6000.0
@export var rev_limiter_rpm: float = 6400.0
@export var idle_rpm: float = 800.0
@export var max_torque: float = 155.0
@export var torque_curve: Curve

@export_category("Engine Dynamics")
@export var engine_drag_base: float = 12.0
@export var engine_drag_multiplier: float = 0.008
@export var engine_inertia: float = 0.15

var current_rpm: float = 0.0
var throttle: float = 0.0

func get_output_torque(feedback_rpm: float) -> float:
	current_rpm = max(feedback_rpm, 0.0)

	# 1. Internal mechanical drag, which is always present.
	var internal_drag = engine_drag_base + current_rpm * engine_drag_multiplier
	# Add a significant drag penalty for revving past the redline.
	if current_rpm > max_rpm:
		internal_drag += (current_rpm - max_rpm) * 0.5

	# 2. Driver's requested torque based on throttle input and the torque curve.
	var torque_mult: float
	if torque_curve:
		torque_mult = torque_curve.sample_baked(clamp(current_rpm / max_rpm, 0.0, 1.0))
	else:
		# Use a sine curve as a fallback if no curve is provided.
		torque_mult = sin(clamp(current_rpm / max_rpm, 0.0, 1.0) * PI)

	# Simulate fuel cut-off for the rev limiter.
	var fuel_cut = 0.0 if current_rpm > rev_limiter_rpm else 1.0
	var driver_torque = max_torque * torque_mult * throttle * fuel_cut

	# 3. Idle control (ECU anti-stall).
	# Activates only when off-throttle and RPM is near idle to prevent stalling.
	var idle_torque = 0.0
	if throttle <= 0.05 and current_rpm < idle_rpm + 200.0:
		var rpm_drop = idle_rpm - current_rpm
		# The ECU's goal is to compensate for internal drag, maintain idle, and provide
		# a small amount of torque for automatic transmission creep (+15 Nm).
		# Note: internal_drag is subtracted globally at the end to avoid double-counting.
		var raw_idle_target = rpm_drop * 1.5 + 15.0
		idle_torque = clamp(raw_idle_target, 0.0, max_torque * 0.85)

	# Final net output torque.
	# Examples:
	# - Coasting at high speed: driver=0, idle=0 -> negative output = engine braking.
	# - Idling/Creeping: driver=0, idle≈27 -> net output≈15 Nm (27-12=15).
	# - Full throttle: driver=155, idle=0 -> net output≈143 Nm.
	return (driver_torque + idle_torque) - internal_drag

## Bidirectional data flow for drivetrain simulation.
func process_drivetrain(dt: float) -> void:
	# Pass 1: Get the resulting RPM from the downstream component (e.g., gearbox).
	var target_rpm = current_rpm
	if output_node and output_node.has_method("get_feedback_rpm"):
		target_rpm = output_node.get_feedback_rpm(current_rpm, dt)
	
	# Engine never stalls (for now), so enforce idle RPM as a minimum.
	current_rpm = max(target_rpm, idle_rpm)

	# Pass 2: Push the calculated torque to the downstream component.
	var out_torque = get_output_torque(current_rpm)
	if output_node and output_node.has_method("push_drive_torque"):
		output_node.push_drive_torque(out_torque, engine_inertia, dt)

func get_debug_info() -> Dictionary:
	return {
		"rpm": current_rpm,
		"max_rpm": max_rpm,
		"throttle": throttle,
		"output_torque": get_output_torque(current_rpm),
	}
