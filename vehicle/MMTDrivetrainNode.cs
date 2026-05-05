// res://vehicle/MMTDrivetrainNode.cs
using Godot;

/// <summary>
/// Base class for drivetrain components, operating on a two-pass simulation model.
/// 1. Bottom-up pass (GetFeedbackRpm): Nodes report their effective RPM upstream.
/// 2. Top-down pass (PushDriveTorque): Torque is pushed from the power source downstream.
/// </summary>
[GlobalClass]
public partial class MMTDrivetrainNode : Node
{
	/// <summary>
	/// Pass 1 (Bottom-up): Calculates and returns the equivalent RPM to the upstream node.
	/// This virtual method is intended to be overridden by subclasses.
	/// </summary>
	public virtual float GetFeedbackRpm(float upstreamRpm, float dt) => 0.0f;

	/// <summary>
	/// Pass 2 (Top-down): Receives and distributes torque and inertia from an upstream node.
	/// This virtual method is intended to be overridden by subclasses.
	/// </summary>
	public virtual void PushDriveTorque(float inTorque, float inInertia, float dt) { }
}
