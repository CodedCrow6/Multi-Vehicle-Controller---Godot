// res://vehicle/MMTEngineComponent.cs
using Godot;

/// <summary>
/// Represents the engine, acting as the primary power source in the drivetrain.
/// This component initiates the two-pass simulation by calculating torque and
/// pushing it down to the connected output node.
/// </summary>
[GlobalClass]
public partial class MMTEngineComponent : MMTDrivetrainNode
{
	[ExportCategory("Connections")]
	[Export] public MMTDrivetrainNode OutputNode;

	[ExportCategory("Engine Params")]
	[Export] public float MaxRpm = 2100.0f;
	[Export] public float RevLimiterRpm = 2200.0f;
	[Export] public float IdleRpm = 500.0f;
	[Export] public float MaxTorque = 2200.0f;
	[Export] public Curve TorqueCurve;

	[ExportCategory("Engine Dynamics")]
	[Export] public float EngineDragBase = 45.0f;
	[Export] public float EngineDragMultiplier = 0.008f;
	[Export] public float EngineInertia = 3.5f;

	public float CurrentRpm { get; private set; } = 500.0f;
	public float Throttle { get; set; } = 0.0f;

	public float GetOutputTorque(float feedbackRpm)
	{
		CurrentRpm = Mathf.Max(feedbackRpm, 0.0f);

		float internalDrag = EngineDragBase + CurrentRpm * EngineDragMultiplier;
		if (CurrentRpm > MaxRpm) internalDrag += (CurrentRpm - MaxRpm) * 0.5f;

		// Use the provided torque curve, or fall back to a sine wave approximation if null.
		float torqueMult = TorqueCurve != null ? 
			TorqueCurve.SampleBaked(Mathf.Clamp(CurrentRpm / MaxRpm, 0.0f, 1.0f)) : 
			Mathf.Sin(Mathf.Clamp(CurrentRpm / MaxRpm, 0.0f, 1.0f) * Mathf.Pi);

		float fuelCut = CurrentRpm > RevLimiterRpm ? 0.0f : 1.0f;
		float driverTorque = MaxTorque * torqueMult * Throttle * fuelCut;

		// Apply a simple P-controller for idle speed to prevent stalling.
		// When RPM drops below idle, apply torque to bring it back up.
		float idleTorque = 0.0f;
		if (Throttle <= 0.05f && CurrentRpm < IdleRpm + 200.0f)
		{
			float rpmDrop = IdleRpm - CurrentRpm;
			idleTorque = Mathf.Clamp(rpmDrop * 1.5f + 15.0f, 0.0f, MaxTorque * 0.85f);
		}

		return (driverTorque + idleTorque) - internalDrag;
	}

	/// <summary>
	/// Drives the two-pass simulation for the entire drivetrain connected to this engine.
	/// </summary>
	public void ProcessDrivetrain(float dt)
	{
		// Pass 1 (Bottom-up): Get feedback RPM from the drivetrain.
		float feedbackRpm = CurrentRpm;
		if (OutputNode != null)
			feedbackRpm = OutputNode.GetFeedbackRpm(CurrentRpm, dt);
		
		CurrentRpm = Mathf.Max(feedbackRpm, IdleRpm);
		
		// Pass 2 (Top-down): Calculate and push drive torque through the drivetrain.
		float outTorque = GetOutputTorque(CurrentRpm);
		if (OutputNode != null)
			OutputNode.PushDriveTorque(outTorque, EngineInertia, dt);
	}

	public Godot.Collections.Dictionary GetDebugInfo()
	{
		return new Godot.Collections.Dictionary {
			{"rpm", CurrentRpm}, {"max_rpm", MaxRpm},
			{"throttle", Throttle}, {"output_torque", GetOutputTorque(CurrentRpm)}
		};
	}
}
