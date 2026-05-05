// res://vehicle/MMTClutchBrakeDifferential.cs
using Godot;

/// <summary>
/// Implements a clutch-brake differential system for tracked vehicles.
/// This system steers by disengaging the clutch on one side and, for sharper turns,
/// applying a brake to that same side.
/// </summary>
[GlobalClass]
public partial class MMTClutchBrakeDifferential : MMTDrivetrainNode
{
	[Export] public MMTTrackComponent LeftTrack;
	[Export] public MMTTrackComponent RightTrack;
	
	[Export] public float SteerDeadzone = 0.15f;

	/// <summary>
	/// The steering input threshold above which the brake on the inner track begins to engage.
	/// </summary>
	[Export(PropertyHint.Range, "0.5, 1.0, 0.01")] public float BrakeEngageThreshold = 0.85f;
	
	[Export] public float SteerBrakeTorque = 60000.0f;

	public float CurrentSteer { get; set; } = 0.0f;

	public override float GetFeedbackRpm(float upstreamRpm, float dt)
	{
		float rpmL = LeftTrack != null ? LeftTrack.GetFeedbackRpm(upstreamRpm, dt) : 0.0f;
		float rpmR = RightTrack != null ? RightTrack.GetFeedbackRpm(upstreamRpm, dt) : 0.0f;

		float steerAbs = Mathf.Abs(CurrentSteer);

		if (steerAbs <= SteerDeadzone)
		{
			// Driving straight, RPM is the average of both tracks.
			return (rpmL + rpmR) * 0.5f;
		}

		// During a turn, the engine should only receive RPM feedback from the powered (outer) track.
		// This prevents the free-rolling (inner) track from dragging down the engine RPM and causing a loss of power.
		if (CurrentSteer < -SteerDeadzone) return rpmR; // Turning left, power is on the right track.
		if (CurrentSteer > SteerDeadzone) return rpmL;  // Turning right, power is on the left track.
		
		// This line should not be reached in normal operation, but serves as a fallback.
		return (rpmL + rpmR) * 0.5f;
	}


	public override void PushDriveTorque(float inTorque, float inInertia, float dt)
	{
		float torqueL = 0, torqueR = 0;
		float brakeL = 0, brakeR = 0;
		float steerAbs = Mathf.Abs(CurrentSteer);

		if (steerAbs <= SteerDeadzone)
		{
			// In the deadzone (driving straight): distribute torque evenly.
			torqueL = inTorque * 0.5f;
			torqueR = inTorque * 0.5f;
		}
		else
		{
			// Outside the deadzone (turning).
			if (CurrentSteer > SteerDeadzone) // Turning right
			{
				// Power is fully applied to the outer (left) track.
				// The inner (right) track's clutch is disengaged, receiving no torque.
				torqueL = inTorque;
				torqueR = 0;

				if (steerAbs > BrakeEngageThreshold)
				{
					// For sharp turns, apply brake to the inner track.
					// The brake force is interpolated linearly from the threshold to the max input,
					// simulating a progressive brake application as the steering lever is pulled further.
					float brakePower = Mathf.InverseLerp(BrakeEngageThreshold, 1.0f, steerAbs);
					brakeR = brakePower * SteerBrakeTorque;
				}
			}
			else // Turning left (CurrentSteer < -SteerDeadzone)
			{
				// Power is fully applied to the outer (right) track.
				// The inner (left) track's clutch is disengaged.
				torqueR = inTorque;
				torqueL = 0;

				if (steerAbs > BrakeEngageThreshold)
				{
					float brakePower = Mathf.InverseLerp(BrakeEngageThreshold, 1.0f, steerAbs);
					brakeL = brakePower * SteerBrakeTorque;
				}
			}
		}

		// Apply the calculated torque and brake values to the tracks.
		float inertiaEach = inInertia * 0.5f;

		if (LeftTrack != null)
		{
			LeftTrack.PushDriveTorque(torqueL, inertiaEach, dt);
			LeftTrack.ApplySteerBrake(brakeL);
		}
		if (RightTrack != null)
		{
			RightTrack.PushDriveTorque(torqueR, inertiaEach, dt);
			RightTrack.ApplySteerBrake(brakeR);
		}
	}

	public Godot.Collections.Dictionary GetDebugInfo()
	{
		string mode = "straight";
		if (CurrentSteer < -SteerDeadzone) mode = "left_turn";
		else if (CurrentSteer > SteerDeadzone) mode = "right_turn";
		
		return new Godot.Collections.Dictionary 
		{ 
			{"steer_input", CurrentSteer}, 
			{"mode", mode} 
		};
	}
}
