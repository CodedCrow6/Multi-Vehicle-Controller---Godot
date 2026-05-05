// res://vehicle/visuals/MMTTankWheelVisualizer.cs
using Godot;

[GlobalClass]
public partial class MMTTankWheelVisualizer : Node3D
{
	public enum WheelType { RoadWheel, Sprocket, Idler }

	[ExportCategory("Definition")]
	[Export] public WheelType Definition { get; set; } = WheelType.RoadWheel;
	[Export] public float WheelRadius { get; set; } = 0.415f;

	[ExportCategory("Physics References")]
	[Export] public MMTRoadWheelComponent PhysicsRoadWheel { get; set; }
	[Export] public MMTTrackComponent TrackComponent { get; set; }

	[ExportCategory("Visual Nodes")]
	[Export] public Node3D HubNode { get; set; }
	[Export] public Node3D WheelMesh { get; set; }
	[Export] public Node3D TrailingArmMesh { get; set; }

	[ExportCategory("Settings")]
	[Export] public bool ReverseSpinDirection { get; set; } = false;
	[Export] public float VisualYOffset { get; set; } = 0.0f;

	private float _currentSpinAngle = 0.0f;

	public override string[] _GetConfigurationWarnings()
	{
		if (HubNode == null || WheelMesh == null)
		{
			return new string[] { "Missing visual node bindings (HubNode or WheelMesh)!" };
		}
		if (Definition == WheelType.RoadWheel && PhysicsRoadWheel == null)
		{
			return new string[] { "Road wheels must have a PhysicsRoadWheel assigned!" };
		}
		return null;
	}

	public override void _Process(double delta)
	{
		if (HubNode == null || WheelMesh == null)
		{
			return;
		}

		if (Engine.IsEditorHint())
		{
			EditorProcess();
		}
		else
		{
			RuntimeProcess((float)delta);
		}
	}

	private void EditorProcess()
	{
		// Reset visual state in the editor for a clean default pose.
		Vector3 hubPos = HubNode.Position;
		Vector3 wheelRot = WheelMesh.Rotation;
		
		hubPos.Y = (Definition == WheelType.RoadWheel) ? VisualYOffset : 0.0f;
		wheelRot.X = 0.0f;
		
		HubNode.Position = hubPos;
		WheelMesh.Rotation = wheelRot;

		if (TrailingArmMesh != null && Definition == WheelType.RoadWheel)
		{
			Vector3 armRot = TrailingArmMesh.Rotation;
			armRot.X = 0.0f;
			TrailingArmMesh.Rotation = armRot;
		}
	}

	private void RuntimeProcess(float delta)
	{
		float surfaceVel = 0.0f;

		// Update Suspension & Get Surface Velocity
		if (Definition == WheelType.RoadWheel && PhysicsRoadWheel != null)
		{
			float compression = PhysicsRoadWheel.CurrentCompression;
			float restLength = PhysicsRoadWheel.RestLength;
			float travel = restLength * (1.0f - compression);
			
			Vector3 hubPos = HubNode.Position;
			hubPos.Y = -travel + VisualYOffset;
			HubNode.Position = hubPos;

			if (TrailingArmMesh != null)
			{
				// NOTE: The divisor (0.5) is the physical arm length in meters.
				// This value must match the corresponding physics setting for accurate visualization.
				float angle = Mathf.Asin(Mathf.Clamp(travel / 0.5f, -1.0f, 1.0f));
				Vector3 armRot = TrailingArmMesh.Rotation;
				armRot.X = angle;
				TrailingArmMesh.Rotation = armRot;
			}

			if (PhysicsRoadWheel.TrackParent is MMTTrackComponent trackParent)
			{
				surfaceVel = trackParent.TrackSurfaceVel;
			}
		}
		else if ((Definition == WheelType.Sprocket || Definition == WheelType.Idler) && TrackComponent != null)
		{
			surfaceVel = TrackComponent.TrackSurfaceVel;
		}

		// Update Wheel Spin
		// Convention: Positive surface_vel (forward) causes clockwise spin (increasing rotation.x).
		float spinSpeed = surfaceVel / Mathf.Max(WheelRadius, 0.01f); // Avoid division by zero.
		if (ReverseSpinDirection)
		{
			spinSpeed = -spinSpeed;
		}

		// Use positive modulo to keep the angle in the [0, TAU] range, which is robust for negative speeds.
		_currentSpinAngle = Mathf.PosMod(_currentSpinAngle + spinSpeed * delta, Mathf.Tau);
		
		Vector3 wheelRot = WheelMesh.Rotation;
		wheelRot.X = _currentSpinAngle;
		WheelMesh.Rotation = wheelRot;
	}
}
