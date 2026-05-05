// res://vehicle/MMTTrackComponent.cs
using Godot;
using System;
using System.Collections.Generic;

[GlobalClass]
public partial class MMTTrackComponent : Node3D
{
	#region Export Properties
	[ExportCategory("Track Physics")]
	[Export] public float SprocketRadius = 0.32f;
	[Export] public float TrackInertia = 35.0f;
	[Export] public float TrackMechanicalFriction = 250.0f;
	[Export] public float MaxBrakeTorque = 80000.0f;

	[ExportCategory("Track Tension Physics")]
	[Export] public float TrackTensionStiffness = 80000.0f;
	#endregion

	#region Public State
	public float SpinVel { get; private set; } = 0.0f;
	public float TrackSurfaceVel { get; private set; } = 0.0f;
	public float TrackRpm { get; private set; } = 0.0f;
	public float LoadTorque { get; private set; } = 0.0f;
	public float DriveTorque { get; private set; } = 0.0f;
	public float DrivetrainInertia { get; private set; } = 0.0f;
	public float CurrentTensionForce { get; private set; } = 0.0f;
	public float TrackDistance { get; private set; } = 0.0f;
	public float CurrentVisualGeometryLength { get; set; } = 0.0f; // Set by Visualizer
	#endregion

	#region Internal State
	private float _physicalTrackLength = 0.0f;
	private float _steerBrake = 0.0f;
	private List<MMTRoadWheelComponent> _roadWheels = new List<MMTRoadWheelComponent>();
	private RigidBody3D _parentBody;
	#endregion

	public override void _Ready()
	{
		// Traverse up the scene tree to find the parent RigidBody3D.
		Node p = GetParent();
		while (p != null)
		{
			if (p is RigidBody3D rb)
			{
				_parentBody = rb;
				break;
			}
			p = p.GetParent();
		}

		// Discover and configure all child road wheels.
		foreach (Node child in GetChildren())
		{
			if (child is MMTRoadWheelComponent rw)
			{
				_roadWheels.Add(rw);
				rw.TrackParent = this;
			}
		}
	}

	/// <summary>
	/// Applies steering brake torque for the current physics frame. Called by the differential.
	/// </summary>
	public void ApplySteerBrake(float torque)
	{
		_steerBrake = torque;
	}

	/// <summary>
	/// Processes the core track physics for one substep.
	/// </summary>
	public void ProcessTrackPhysics(float dt, float brakeInput)
	{
		// 1. Calculate track tension force based on stretch.
		if (_physicalTrackLength > 0.0f)
		{
			float stretch = CurrentVisualGeometryLength - _physicalTrackLength;
			CurrentTensionForce = Mathf.Max(0.0f, stretch) * TrackTensionStiffness;
		}
		else
		{
			CurrentTensionForce = 0.0f;
		}

		// 2. Aggregate load torque from all road wheels.
		LoadTorque = 0.0f;
		foreach (var rw in _roadWheels)
		{
			LoadTorque += rw.WheelLoadTorque;
		}

		float totalInertia = TrackInertia + DrivetrainInertia;

		// 3. Calculate net torque from drive and load.
		float netTorque = DriveTorque + LoadTorque;

		// 4. Apply viscous damping.
		float viscousDampingTorque = SpinVel * 150.0f;
		netTorque -= viscousDampingTorque;

		// 5. Implicit Resistive Solver: Apply friction and brakes.
		// This solver prevents oscillation and instability when stopping.
		bool isNearStop = Mathf.Abs(SpinVel) < 0.1f;
		float stictionMultiplier = isNearStop ? 1.5f : 1.0f;
		float internalFriction = TrackMechanicalFriction * stictionMultiplier;
		float actualBrake = (brakeInput * MaxBrakeTorque) + _steerBrake;
		float totalResistiveTorque = actualBrake + internalFriction;

		if (totalResistiveTorque > 0.01f)
		{
			float torqueToStop = netTorque + (SpinVel * totalInertia / dt);
			float appliedResistiveTorque = -Mathf.Clamp(torqueToStop, -totalResistiveTorque, totalResistiveTorque);
			netTorque += appliedResistiveTorque;
		}

		// 6. Calculate explicit angular acceleration.
		float angularAccel = netTorque / Mathf.Max(totalInertia, 1.0f);
		float deltaSpin = Mathf.Clamp(angularAccel * dt, -50.0f, 50.0f);

		// 7. Predictive Ground Coupling (Implicit Euler): Couple track speed to ground speed.
		int groundedWheels = 0;
		foreach (var rw in _roadWheels) { if (rw.IsGrounded) groundedWheels++; }

		float implicitFactor = 0.0f;
		float targetSpin = 0.0f;

		if (_parentBody != null && groundedWheels > 0)
		{
			Vector3 offset = GlobalPosition - _parentBody.GlobalPosition;
			Vector3 trackPointVel = _parentBody.LinearVelocity + _parentBody.AngularVelocity.Cross(offset);
			float trackForwardSpeed = -_parentBody.GlobalTransform.Basis.Z.Dot(trackPointVel);
			targetSpin = trackForwardSpeed / Mathf.Max(SprocketRadius, 0.01f);

			var refStiffness = _roadWheels[0].TireLongStiffness;
			var groundDamping = refStiffness * groundedWheels * (SprocketRadius * SprocketRadius);
			
			// Reduce the ground coupling effect based on slip and drive torque.
			// This allows the track to spin and slip realistically under high power or when climbing.
			float slip = Mathf.Abs(targetSpin - SpinVel);
			float slipDiscount = 1.0f / (1.0f + slip / 2.0f);
			
			// The more power the engine applies (e.g., starting from a stop), the less the track is "stuck" to the ground, allowing it to spin up.
			float overpowerRatio = Mathf.Abs(DriveTorque) / Mathf.Max(totalInertia, 1.0f);
			float driveDiscount = 1.0f / (1.0f + overpowerRatio * 0.15f); 
			
			implicitFactor = (groundDamping * dt * slipDiscount * driveDiscount) / Mathf.Max(totalInertia, 1.0f);
			implicitFactor = Mathf.Min(implicitFactor, 0.8f); 
		}

		SpinVel = (SpinVel + deltaSpin + targetSpin * implicitFactor) / (1.0f + implicitFactor);

		// Denoise very small spin values.
		if (Mathf.Abs(SpinVel) < 0.005f) SpinVel = 0.0f;

		TrackSurfaceVel = SpinVel * SprocketRadius;
		TrackRpm = (SpinVel * 60.0f) / (Mathf.Pi * 2.0f);
		_steerBrake = 0.0f;
		TrackDistance += TrackSurfaceVel * dt;
	}

	#region Drivetrain Interface
	public float GetFeedbackRpm(float upstreamRpm, float dt)
	{
		return TrackRpm;
	}

	public void PushDriveTorque(float inTorque, float inInertia, float dt)
	{
		DriveTorque = inTorque;
		DrivetrainInertia = inInertia;
	}
	#endregion

	#region Visualizer Interface
	public void SetVisualTrackLength(float length)
	{
		_physicalTrackLength = length;
	}
	#endregion

	#region Debugging API
	/// <summary>
	/// Returns a dictionary of debug information for display panels.
	/// </summary>
	public Godot.Collections.Dictionary GetDebugInfo()
	{
		// Count grounded wheels here to avoid exposing the private list.
		int grounded = 0;
		foreach (var rw in _roadWheels)
		{
			if (rw.IsGrounded) grounded++;
		}

		return new Godot.Collections.Dictionary
		{
			{ "rpm", TrackRpm },
			{ "surface_vel", TrackSurfaceVel },
			{ "load_torque", LoadTorque },
			{ "drive_torque", DriveTorque },
			{ "steer_brake_pending", _steerBrake },
			{ "grounded_wheels", grounded },
			{ "total_wheels", _roadWheels.Count }
		};
	}

	/// <summary>
	/// Returns an array of visualization data for all road wheels on this track.
	/// Each element is a Dictionary returned by MMTRoadWheelComponent.GetWheelVizData().
	/// </summary>
	public Godot.Collections.Array GetAllWheelVizData()
	{
		var result = new Godot.Collections.Array();
		foreach (var rw in _roadWheels)
		{
			result.Add(rw.GetWheelVizData());
		}
		return result;
	}
	#endregion
}
