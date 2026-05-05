# res://vehicle/visuals/mmt_wheel_visualizer.gd
extends Node3D
class_name MMTWheelVisualizer

@export_category("Physics Reference")
## The physics wheel component that this visualizer will read data from.
@export var physics_wheel: MMTWheelComponent

@export_category("Visual Nodes")
## The suspension hub/knuckle node. It handles vertical travel (suspension) and Y-axis rotation (steering).
@export var hub_node: Node3D
## The wheel mesh node. It handles the spinning rotation around its local X-axis.
@export var wheel_mesh: Node3D
## [Optional] The lower part of the strut/damper mesh that moves with the hub.
@export var lower_strut_mesh: Node3D

@export_category("Settings")
## If the wheel mesh is mirrored (e.g., for the right side), check this to reverse the spin direction.
@export var reverse_spin_direction: bool = false
## A visual-only Y-offset for the suspension mounting point, used for fine-tuning the model's position.
@export var visual_y_offset: float = 0.0

var _current_spin_angle: float = 0.0

func _ready() -> void:
	if not physics_wheel or not hub_node or not wheel_mesh:
		push_warning("MMTWheelVisualizer: Required node references are not set! - " + name)
		set_process(false)

# Visuals are updated in _process(), not _physics_process().
# This allows for smooth interpolation independent of the physics tick rate, preventing visual stutter.
func _process(delta: float) -> void:
	if not physics_wheel.parent_body:
		return
	
	# 1. Suspension Travel
	# 'current_compression' is a ratio from 0.0 (extended) to 1.0 (compressed).
	var travel_distance: float = physics_wheel.rest_length * (1.0 - physics_wheel.current_compression)
	
	# The hub moves upwards (negative local Y) as the suspension compresses.
	hub_node.position.y = -travel_distance + visual_y_offset
	
	# 2. Steering
	hub_node.rotation.y = physics_wheel.steer_angle
	
	# 3. Wheel Spin
	var spin_speed: float = physics_wheel.spin_vel
	if reverse_spin_direction:
		spin_speed = -spin_speed
		
	_current_spin_angle += spin_speed * delta
	
	# Wrap the angle to the [0, TAU] range to prevent floating-point precision issues over time.
	_current_spin_angle = wrapf(_current_spin_angle, 0.0, TAU)
	
	# Assumes the wheel mesh is oriented to spin around its local X-axis.
	wheel_mesh.rotation.x = _current_spin_angle
