# res://vehicle/mmt_anti_roll_bar.gd
extends MMTForceComponentTEMP
class_name MMTAntiRollBarComponent

@export var left_wheel: MMTWheelComponent
@export var right_wheel: MMTWheelComponent
## Torsional stiffness of the anti-roll bar. Higher values mean a stiffer bar.
@export var stiffness: float = 25000.0

func apply_custom_forces(_state: PhysicsDirectBodyState3D, _dt: float) -> void:
	if not (left_wheel and right_wheel):
		return

	# The anti-roll bar force is calculated even for airborne wheels.
	# The wheel's own apply_custom_forces function will ignore this force if its
	# raycast isn't hitting the ground, preventing any "phantom" forces on the body.
	
	var comp_l: float = left_wheel.current_compression
	var comp_r: float = right_wheel.current_compression

	# This difference indicates how much more the left wheel is compressed than the right.
	var diff: float = comp_l - comp_r
	var anti_roll_force: float = diff * stiffness

	# The core principle is load transfer. A larger compression on one side
	# results in a force that pushes that side up and the opposite side down.
	left_wheel.arb_force = anti_roll_force
	right_wheel.arb_force = -anti_roll_force
