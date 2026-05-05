// res://vehicle/MMTForceComponent.cs
using Godot;

/// <summary>
/// A base component for applying custom physical forces to a Rigidbody.
/// It also implements the MMTDrivetrainNode interface via duck-typing to act as a
/// "terminator" node at the end of a drivetrain chain, preventing errors.
/// </summary>
[GlobalClass]
public partial class MMTForceComponent : Marker3D
{
	/// <summary>
	/// Virtual method for applying custom physics forces. Subclasses must override
	/// this to implement their specific force calculations (e.g., tire friction).
	/// </summary>
	public virtual void ApplyCustomForces(PhysicsDirectBodyState3D state, float dt)
	{
		GD.PushWarning("MMTForceComponent.ApplyCustomForces() should be overridden in a subclass.");
	}

	/// <summary>
	/// Drivetrain Interface (Duck-typing): Safely terminates the feedback RPM pass.
	/// </summary>
	public virtual float GetFeedbackRpm(float upstreamRpm, float dt)
	{
		return 0.0f;
	}

	/// <summary>
	/// Drivetrain Interface (Duck-typing): Safely terminates the push torque pass.
	/// </summary>
	public virtual void PushDriveTorque(float inTorque, float inInertia, float dt)
	{
		// This is a terminal node; it absorbs the torque and does nothing.
	}
}
