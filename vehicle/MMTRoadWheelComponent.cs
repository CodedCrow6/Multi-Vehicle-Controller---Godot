// res://vehicle/MMTRoadWheelComponent.cs
using Godot;
using System;

[GlobalClass]
public partial class MMTRoadWheelComponent : MMTForceComponent
{
	// =======================================================================
	// Export Properties
	// =======================================================================
	[ExportCategory("Suspension Feel & Unsprung Mass")]
	[Export(PropertyHint.Range, "5.0, 50.0")] public float WheelRiseSpeed = 15.0f;
	[Export(PropertyHint.Range, "1.0, 20.0")] public float WheelDropBaseSpeed = 8.0f;  // Base speed for the wheel to fall when airborne.
	[Export] public float TrackTensionLiftFactor = 20000.0f; // How much track tension resists the wheel from dropping.

	[ExportCategory("Track Footprint (Ray Grid)")]
	[Export] public float TrackWidth       = 0.5f;
	[Export] public float WheelRadius      = 0.415f;
	[Export] public float TrackThickness   = 0.05f;
	[Export(PropertyHint.Range, "1,7")] public int LongRayCount     = 5;
	[Export(PropertyHint.Range, "1,5")] public int LatRayCount      = 3;
	[Export(PropertyHint.Range, "0.5,2.0")] public float TrackBridgeRatio = 1.25f;

	[ExportCategory("Suspension & Kinematics")]
	[Export] public float RestLength          = 0.45f;
	[Export] public float SpringStiffness     = 180000.0f;
	[Export] public float CompressionDamping  = 25000.0f; 
	[Export] public float ReboundDamping      = 12000.0f; 
	[Export] public float TrailingArmLeverage = 0.15f;

	[ExportCategory("Suspension Limits (Bump Stop)")]
	[Export(PropertyHint.Range, "0.5,0.95")] 
	public float BumpStopThreshold = 0.80f; 
	
	[Export] 
	public float BumpStopStiffness = 600000.0f;

	[ExportCategory("Track Friction (Bristle Model)")]
	[Export] public float TireLatStiffness    = 100000.0f;
	[Export] public float TireLongStiffness   = 150000.0f;
	[Export] public float RelaxationLength    = 0.15f;
	[Export] public float FrictionCoefficient = 1.1f;

	[ExportCategory("Heavy Wheel Physics")]
	[Export] public float WheelInertia = 25.0f;
	[Export(PropertyHint.Layers3DPhysics)] public uint GroundCollisionMask = 1;

	[ExportCategory("Substepping")]
	[Export(PropertyHint.Range, "1,8")] public int PhysicsSubsteps = 4;

	// =======================================================================
	// Public State
	// =======================================================================

	public float   CurrentCompression { get; private set; } = 0.0f;
	public float   WheelLoadTorque    { get; private set; } = 0.0f;
	public bool    IsGrounded         { get; private set; } = false;
	public Vector3 GyroscopicTorque   { get; private set; } = Vector3.Zero;

	public Vector3 WheelHubWorldPos => _wheelHubWorldPos;

	[Export] public MMTTrackComponent TrackParent          { get; set; }
	[Export] public float             AppliedDownwardTension = 0.0f;

	// =======================================================================
	// Visualization Cache (For Debug Display)
	// =======================================================================

	/// <summary>
	/// A record for visualizing a single raycast. Using a struct to avoid heap allocation.
	/// </summary>
	private struct RayVizRecord
	{
		public float XOffset;
		public float ZOffset;
		public float DepthH;        // Depth from the virtual capsule's surface to its bottom.
		public Vector3 HitPosition;
		public Vector3 HitNormal;
		public bool IsHit;
		public float Compression;
	}

	// Raycast cache: Pre-allocated in _Ready, overwritten each frame in MacroUpdateRaycasts.
	private RayVizRecord[] _rayVizCache = Array.Empty<RayVizRecord>();
	private int            _rayVizCount = 0;

	// Force cache: Written in the last micro-step of MicroCalculateForces for 3D arrow visualization.
	private Vector3 _vizSpringForceWorld   = Vector3.Zero;
	private Vector3 _vizFrictionForceWorld = Vector3.Zero;

	// =======================================================================
	// Internal State
	// =======================================================================

	private RigidBody3D _parentBody;
	private Transform3D _localTransformCache;
	private bool        _cacheInitialized = false;

	// Pre-allocated query objects to avoid GC overhead.
	private PhysicsRayQueryParameters3D  _rayQuery;
	private Godot.Collections.Array<Rid> _excludeArray;

	// Sub-step integration state
	private Vector2 _tireDeflection         = Vector2.Zero;
	private Vector3 _macroAvgHitPoint;
	private Vector3 _macroAvgNormal;
	private float   _macroMaxCompression;
	private Vector3 _accumulatedForce;
	private Vector3 _accumulatedForceOffset;
	private int     _forceAccumulationCount;
	private Vector3 _wheelHubWorldPos = Vector3.Zero;

	// =======================================================================
	// Lifecycle
	// =======================================================================

	public override void _Ready()
	{
		if (Engine.IsEditorHint()) return;

		// Traverse up the scene tree to find the main chassis RigidBody3D.
		Node p = GetParent();
		while (p != null)
		{
			if (p is RigidBody3D rb) { _parentBody = rb; break; }
			p = p.GetParent();
		}

		if (TrackParent == null)
			TrackParent = GetParent() as MMTTrackComponent;

		_excludeArray = new Godot.Collections.Array<Rid>();
		if (_parentBody != null) _excludeArray.Add(_parentBody.GetRid());

		_rayQuery = new PhysicsRayQueryParameters3D
		{
			CollisionMask = GroundCollisionMask,
			Exclude       = _excludeArray
		};

		// Pre-allocate ray visualization cache.
		// The array is not resized during runtime to prevent allocations.
		int maxRays  = LongRayCount * LatRayCount;
		_rayVizCache = new RayVizRecord[maxRays];
		_rayVizCount = 0;
	}

	// =======================================================================
	// MMTForceComponent Interface
	// =======================================================================

	/// <summary>
	/// Implements the base class interface, providing a standard single-step entry point
	/// for scenarios not using an external sub-step loop.
	/// </summary>
	public override void ApplyCustomForces(PhysicsDirectBodyState3D state, float dt)
	{
		if (Engine.IsEditorHint() || _parentBody == null) return;

		MacroUpdateRaycasts(state);

		float microDt = dt / PhysicsSubsteps;
		for (int i = 0; i < PhysicsSubsteps; i++)
			MicroCalculateForces(state, microDt);

		ApplyAccumulatedForces(state, PhysicsSubsteps);
	}

	// =======================================================================
	// Drivetrain Interface
	// =======================================================================

	public override float GetFeedbackRpm(float upstreamRpm, float dt)
	{
		if (TrackParent != null)
		{
			float trackVel = TrackParent.TrackSurfaceVel;
			float wheelRpm = (trackVel / (2.0f * Mathf.Pi * WheelRadius)) * 60.0f;
			return wheelRpm;
		}
		return 0.0f;
	}

	public override void PushDriveTorque(float inTorque, float inInertia, float dt)
	{
		// Road wheels are passive and driven by the track, so they don't receive drive torque.
	}

	// =======================================================================
	// Macro-Tick: Raycasting (Once per physics frame, expensive)
	// =======================================================================

	public void MacroUpdateRaycasts(PhysicsDirectBodyState3D state)
	{
		if (_parentBody == null) return;
		EnsureCacheInitialized(state);

		var spaceState = state.GetSpaceState();
		Transform3D xform = state.Transform * _localTransformCache;
		Vector3 rayStartBase = xform.Origin;
		Vector3 downDir = -xform.Basis.Y;
		Vector3 forwardDir = -xform.Basis.Z;
		Vector3 rightDir = xform.Basis.X;

		_wheelHubWorldPos = rayStartBase + downDir * (RestLength - _macroMaxCompression);

		float totalW = 0.0f;
		_macroAvgHitPoint = Vector3.Zero;
		_macroAvgNormal = Vector3.Zero;
		_macroMaxCompression = 0.0f;
		IsGrounded = false;

		_rayVizCount = 0;
		_vizSpringForceWorld = Vector3.Zero;
		_vizFrictionForceWorld = Vector3.Zero;
		_accumulatedForce = Vector3.Zero;
		_accumulatedForceOffset = Vector3.Zero;
		_forceAccumulationCount = 0;
		WheelLoadTorque = 0.0f;
		GyroscopicTorque = Vector3.Zero;

		// Define the capsule/stadium shape of the wheel's contact patch.
		float halfSpan = WheelRadius * TrackBridgeRatio;
		// Calculate half the length of the flat bottom section.
		float flatHalfLen = Mathf.Max(0.0f, WheelRadius * (TrackBridgeRatio - 1.0f)); 
		
		float maxRayReach = RestLength + WheelRadius + TrackThickness;

		for (int i = 0; i < LatRayCount; i++)
		{
			// Use cell-centered mapping to prevent rays from landing on extreme edges (where h=0).
			// e.g., for 5 rays: -0.4, -0.2, 0, 0.2, 0.4 (avoids the -0.5 and 0.5 edges).
			float u = LatRayCount <= 0 ? 0.0f : ((float)i + 0.5f) / LatRayCount - 0.5f;
			float xOffset = u * TrackWidth;

			for (int j = 0; j < LongRayCount; j++)
			{
				float v = LongRayCount <= 0 ? 0.0f : ((float)j + 0.5f) / LongRayCount - 0.5f;
				float zOffset = v * halfSpan * 2.0f;

				float h = 0.0f;
				float absZ = Mathf.Abs(zOffset);
				if (absZ <= flatHalfLen)
				{
					h = WheelRadius;
				}
				else
				{
					float arcZ = absZ - flatHalfLen;
					h = Mathf.Sqrt(Mathf.Max(WheelRadius * WheelRadius - arcZ * arcZ, 0.0f));
				}

				Vector3 rayOrigin = rayStartBase + forwardDir * zOffset + rightDir * xOffset;
				Vector3 rayEnd = rayOrigin + downDir * maxRayReach;

				_rayQuery.From = rayOrigin;
				_rayQuery.To = rayEnd;

				var result = spaceState.IntersectRay(_rayQuery);

				// Record data for debug visualization.
				ref RayVizRecord rec = ref _rayVizCache[_rayVizCount++];
				rec.XOffset = xOffset;
				rec.ZOffset = zOffset;
				rec.DepthH  = h;

				if (result.Count > 0)
				{
					Vector3 hitP = (Vector3)result["position"];
					Vector3 hitN = (Vector3)result["normal"];
					float dist = rayOrigin.DistanceTo(hitP);
					
					float depthProfile = RestLength + h;
					float comp = depthProfile - dist + TrackThickness;

					rec.IsHit = comp > 0.0f;
					rec.HitPosition = hitP; 
					rec.HitNormal = hitN;
					rec.Compression = Mathf.Max(comp, 0.0f);

					if (comp > 0.0f)
					{
						IsGrounded = true;
						Vector3 virtualContactP = hitP + hitN * TrackThickness;
						totalW += comp;
						_macroAvgHitPoint += virtualContactP * comp;
						_macroAvgNormal += hitN * comp;
						if (comp > _macroMaxCompression) _macroMaxCompression = comp;
					}
				}
				else
				{
					rec.IsHit = false;
					rec.HitPosition = rayEnd;
					rec.HitNormal = Vector3.Up;
					rec.Compression = 0.0f;
				}
			}
		}

		float targetCompression = 0.0f;
		if (IsGrounded && totalW > 0.001f)
		{
			_macroAvgHitPoint /= totalW;
			_macroAvgNormal = _macroAvgNormal.Normalized();
			targetCompression = Mathf.Clamp(_macroMaxCompression / RestLength, 0.0f, 1.0f);
		}
		else
		{
			IsGrounded = false;
			_macroAvgHitPoint = rayStartBase + downDir * RestLength;
			_macroAvgNormal = Vector3.Up;
		}

		float dt = state.Step;
		float diff = targetCompression - CurrentCompression;
		
		// --- Smoothly track the ground surface to simulate weight ---
		if (diff > 0)
		{
			// Moving up (hitting an obstacle): Limited rise speed simulates the inertia of a heavy wheel.
			CurrentCompression = Mathf.MoveToward(CurrentCompression, targetCompression, dt * WheelRiseSpeed);
		}
		else
		{
			// Dropping down (in the air): The wheel falls, but is held up by the track tension from above.
			// Ensure a minimum drop speed to prevent the wheel from getting stuck in the air.
			float dropSpeed = WheelDropBaseSpeed - Mathf.Clamp(AppliedDownwardTension / TrackTensionLiftFactor, 0.0f, WheelDropBaseSpeed - 1.0f);
			CurrentCompression = Mathf.MoveToward(CurrentCompression, targetCompression, dt * dropSpeed);
		}

		_wheelHubWorldPos = rayStartBase + downDir * (RestLength * (1.0f - CurrentCompression));
	}

	// =======================================================================
	// Micro-Tick: High-Frequency Physics Update (Bristle Friction Model)
	// =======================================================================

	public void MicroCalculateForces(PhysicsDirectBodyState3D state, float microDt)
	{
		Transform3D xform  = state.Transform * _localTransformCache;
		Vector3 forwardDir = -xform.Basis.Z;
		Vector3 rightDir   =  xform.Basis.X;

		Vector3 offset          = _macroAvgHitPoint - state.Transform.Origin;
		Vector3 contactVelocity = state.GetVelocityAtLocalPosition(offset);
		float   suspVelocity    = contactVelocity.Dot(_macroAvgNormal);

		// --- Vertical Suspension Force ---
		
		// 1. Asymmetric Damping
		// Note: suspVelocity < 0 means the suspension is compressing.
		float currentDamping = (suspVelocity < 0.0f) ? CompressionDamping : ReboundDamping;
		float dampingForce = - (suspVelocity * currentDamping);

		// 2. Progressive Bump Stop
		// Simulates a rubber bump stop where resistance increases exponentially with compression.
		float bumpForce = 0.0f;
		if (CurrentCompression > BumpStopThreshold)
		{
			float penetration = CurrentCompression - BumpStopThreshold; 
			// Use a non-linear model: the deeper the compression, the stronger the force.
			bumpForce = penetration * BumpStopStiffness * (1.0f + penetration * 15.0f);
		}

		// 3. Base Spring Force
		float springForce = _macroMaxCompression * SpringStiffness;

		// 4. Combine forces for pure suspension lift
		float pureSuspensionForce = springForce + bumpForce + dampingForce;

		float chassisLiftForce = Mathf.Max(pureSuspensionForce, 0.0f);
		float tireGripLoad     = Mathf.Max(pureSuspensionForce + AppliedDownwardTension, 0.0f);

		// --- Contact Patch Basis Vectors ---
		Vector3 flatForward = (forwardDir - _macroAvgNormal * forwardDir.Dot(_macroAvgNormal)).Normalized();
		Vector3 flatRight   = (rightDir   - _macroAvgNormal * rightDir.Dot(_macroAvgNormal)).Normalized();

		float longVelocity     = contactVelocity.Dot(flatForward);
		float latVelocity      = contactVelocity.Dot(flatRight);
		float tVel             = TrackParent != null ? TrackParent.TrackSurfaceVel : 0.0f;
		float longSlipVelocity = longVelocity - tVel;
		Vector2 localSlipVel   = new Vector2(latVelocity, longSlipVelocity);

		// A first-order bristle model (simplified LuGre) accumulates deflection to provide robust static friction.
		// Always maintain the integration; never forcibly reset _tireDeflection.
		float rollingSpeed = Mathf.Max(Mathf.Abs(tVel), 0.1f);
		float relaxRate    = rollingSpeed / Mathf.Max(RelaxationLength, 0.05f);

		Vector2 steadyState = localSlipVel / relaxRate;
		float   decay       = Mathf.Exp(-relaxRate * microDt);
		_tireDeflection     = steadyState + (_tireDeflection - steadyState) * decay;

		// Calculate dynamic damping (proportional to load) to eliminate micro-oscillations at rest.
		float dynamicDampLong = tireGripLoad * 0.15f; 
		float dynamicDampLat  = tireGripLoad * 0.25f; 
		
		// Smooth low-speed transition: Damping decays at high speeds to avoid excessive drag.
		float speedNormalized = Mathf.Clamp(Mathf.Abs(tVel) / 1.5f, 0.0f, 1.0f);
		float lowSpeedT       = 1.0f - speedNormalized * speedNormalized;

		float desiredLatForce  = -_tireDeflection.X * TireLatStiffness - latVelocity * (dynamicDampLat * lowSpeedT);
		float desiredLongForce = -_tireDeflection.Y * TireLongStiffness - longSlipVelocity * (dynamicDampLong * lowSpeedT);

		// --- Friction Circle Limit (Combined Slip) ---
		float maxFriction = Mathf.Max(tireGripLoad * FrictionCoefficient, 0.0f);
		Vector2 desiredVec  = new Vector2(desiredLatForce, desiredLongForce);

		if (desiredVec.LengthSquared() > maxFriction * maxFriction)
		{
			desiredVec = desiredVec.Normalized() * maxFriction;
			// Back-calculate the bristle deflection to maintain model stability.
			_tireDeflection = new Vector2(
				-desiredVec.X / TireLatStiffness,
				-desiredVec.Y / TireLongStiffness) * 0.5f;
		}
		
		WheelLoadTorque = -desiredVec.Y * WheelRadius;

		// --- Assemble 3D Forces ---
		Vector3 latForce3D  = flatRight   * desiredVec.X;
		Vector3 longForce3D = flatForward * desiredVec.Y;

		_accumulatedForce       += (_macroAvgNormal * chassisLiftForce) + latForce3D + longForce3D;
		_accumulatedForceOffset += offset;
		_forceAccumulationCount++;

		// --- Gyroscopic Torque ---
		float   spinVelForGyro       = tVel / WheelRadius;
		Vector3 wheelAngularMomentum = rightDir * (spinVelForGyro * WheelInertia);
		GyroscopicTorque             = state.AngularVelocity.Cross(wheelAngularMomentum);

		// --- Visualization Force Cache ---
		// Overwritten each micro-step; the last value is used for rendering.
		_vizSpringForceWorld   = _macroAvgNormal * chassisLiftForce;
		_vizFrictionForceWorld = latForce3D + longForce3D;
	}

	// =======================================================================
	// Apply Accumulated Forces
	// =======================================================================

	public void ApplyAccumulatedForces(PhysicsDirectBodyState3D state, int substeps)
	{
		if (!IsGrounded || _forceAccumulationCount <= 0) return;

		Vector3 avgForce  = _accumulatedForce       / substeps;
		Vector3 avgOffset = _accumulatedForceOffset / _forceAccumulationCount;
		state.ApplyForce(avgForce, avgOffset);
	}

	// =======================================================================
	// Visualization Data API (Called by Debug Display)
	// =======================================================================

	/// <summary>
	/// Returns the complete visualization data for this road wheel for the current frame.
	/// Includes ray grid, contact points, normals, and forces.
	/// Called by a debug display script in _Process, not part of the physics calculation.
	/// </summary>
	public Godot.Collections.Dictionary GetWheelVizData()
	{
		Vector3 downDir = -GlobalTransform.Basis.Y;
		Vector3 forwardDir = -GlobalTransform.Basis.Z;
		Vector3 rightDir = GlobalTransform.Basis.X;

		var rayArray = new Godot.Collections.Array();
		for (int i = 0; i < _rayVizCount; i++)
		{
			ref RayVizRecord r = ref _rayVizCache[i];
			
			// Visual trick: Bind the ray's origin to the "actual" wheel hub position after suspension movement.
			Vector3 visualOrigin = _wheelHubWorldPos + forwardDir * r.ZOffset + rightDir * r.XOffset;
			// The visual end of the ray is the bottom of the virtual tire.
			Vector3 visualEnd = visualOrigin + downDir * r.DepthH;

			rayArray.Add(new Godot.Collections.Dictionary
			{
				{ "origin",      visualOrigin  },
				{ "end",         visualEnd     },
				{ "hit_pos",     r.HitPosition },
				{ "hit_normal",  r.HitNormal   },
				{ "is_hit",      r.IsHit       },
				{ "compression", r.Compression },
			});
		}

		return new Godot.Collections.Dictionary
		{
			{ "suspension_top_pos", GlobalPosition         },
			{ "wheel_hub_pos",      _wheelHubWorldPos      },
			// Pass basis vectors to the drawing utility to ensure correct orientation.
			{ "wheel_forward",      forwardDir             }, 
			{ "wheel_down",         downDir                },
			{ "wheel_radius",       WheelRadius            },
			{ "track_bridge_ratio", TrackBridgeRatio       },
			{ "rest_length",        RestLength             },
			{ "is_grounded",        IsGrounded             },
			{ "compression_ratio",  CurrentCompression     },
			{ "avg_hit_point",      _macroAvgHitPoint      },
			{ "avg_normal",         _macroAvgNormal        },
			{ "spring_force",       _vizSpringForceWorld   },
			{ "friction_force",     _vizFrictionForceWorld },
			{ "rays",               rayArray               },
		};
	}

	// =======================================================================
	// Debug Info (For 2D Text Panel)
	// =======================================================================

	public Godot.Collections.Dictionary GetDebugInfo()
	{
		return new Godot.Collections.Dictionary
		{
			{ "is_grounded",       IsGrounded         },
			{ "compression_ratio", CurrentCompression },
			{ "wheel_load_torque", WheelLoadTorque    },
			{ "spring_force_mag",  _vizSpringForceWorld.Length()   },
			{ "friction_force_mag",_vizFrictionForceWorld.Length() },
		};
	}

	// =======================================================================
	// Internal Helpers
	// =======================================================================

	private void EnsureCacheInitialized(PhysicsDirectBodyState3D state)
	{
		if (_cacheInitialized) return;

		// Calculate the local transform of this node relative to the RigidBody3D.
		// This value remains constant and only needs to be calculated once.
		// AffineInverse is safe as the RigidBody is not expected to be scaled.
		_localTransformCache = state.Transform.AffineInverse() * GlobalTransform;
		_cacheInitialized    = true;
	}
}
