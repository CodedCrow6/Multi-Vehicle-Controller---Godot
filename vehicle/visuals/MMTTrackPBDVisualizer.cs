// res://vehicle/visuals/MMTTrackPBDVisualizer.cs
using Godot;
using System;

/// <summary>
/// Visualizes a tank track using a Position Based Dynamics (PBD) simulation.
/// This node simulates the track as a chain of particles and renders it using MultiMeshInstances.
/// It couples with the physical wheel components to react to suspension and apply feedback forces.
/// </summary>
[GlobalClass]
public partial class MMTTrackPBDVisualizer : Node3D
{
	private struct PBDParticle
	{
		public Vector2 Pos;
		public Vector2 PrevPos;
	}

	// A helper struct to hold wheel data for the 2D PBD simulation.
	// Using a strongly-typed MMTRoadWheelComponent reference is preferred over a generic Node.
	private struct WheelData
	{
		public Vector2 Pos; // 2D position in the simulation plane
		public float R; // Radius for collision
		public MMTRoadWheelComponent PhysNode; // Reference to the physics component for feedback
		public float AppliedForce; // Accumulated force to be applied back to the physics node
	}

	// MMT Design Pattern: Strongly Typed Exports.
	// This avoids repeated `as` or `(T)` casting and improves performance.
	[ExportCategory("Track References")]
	[Export] public MMTTrackComponent TrackComponent;
	[Export] public MMTTankWheelVisualizer IdlerVisual;
	[Export] public MMTTankWheelVisualizer SprocketVisual;
	[Export] public Godot.Collections.Array<MMTTankWheelVisualizer> RoadWheelsVisual = new Godot.Collections.Array<MMTTankWheelVisualizer>();

	[ExportCategory("PBD Simulation Settings")]
	[Export] public Godot.Collections.Array<Mesh> TrackLinkMeshes = new Godot.Collections.Array<Mesh>();
	[Export] public int FixedLinkCount = 72;
	[Export] public float TrackPerimeterMultiplier = 1.8f;
	[Export] public int SolverIterations = 40;
	[Export] public float TrackSlackLength = 0.02f;
	[Export(PropertyHint.Range, "0.0,1.0")] public float TrackBendingStiffness = 0.45f;
	[Export] public float ParticleGravity = 9.8f;
	[Export] public float TrackThicknessOffset = 0.04f;

	[ExportCategory("Physics Coupling")]
	[Export] public float TensionFeedbackMultiplier = 80000.0f;
	[Export] public float TrackVelocityDamping = 0.96f;

	[ExportCategory("Mesh Orientation")]
	[Export] public Vector3 MeshRotationOffsetDeg = Vector3.Zero;
	[Export] public bool FlipAxle = false;
	[Export(PropertyHint.Enum, "Center,Pin")] public int LinkPivotType = 0;

	[ExportCategory("Visual Gap & Fit")]
	[Export] public bool EnablePitchAdjustment = true;

	/// <summary>
	/// The original designed physical length (pitch) of a single track link mesh.
	/// If set to a non-zero value, the system will automatically scale the mesh on its Z-axis
	/// to perfectly match the current spacing calculated by the PBD simulation, ensuring a gapless fit.
	/// Set to 0 to disable this auto-fitting feature.
	/// </summary>
	[Export(PropertyHint.Range, "0.0, 0.5, 0.001")] public float DesignedMeshPitch = 0.0f;

	/// <summary>
	/// A manual multiplier to adjust the gap between track links.
	/// The default is 1.0. Decrease this value (e.g., 0.95) to increase the gap and prevent visual overlap.
	/// Increase it to make the links fit more tightly.
	/// </summary>
	[Export(PropertyHint.Range, "0.8, 1.2, 0.005")] public float TrackGapScale = 1.0f;

	/// <summary>
	/// A local Z-axis (forward/backward) position offset for the mesh.
	/// This is useful for correcting 3D models where the pivot point is not aligned
	/// with the center or the pin of the track link.
	/// </summary>
	[Export(PropertyHint.Range, "-0.2, 0.2, 0.001")] public float PivotOffsetZ = 0.0f;


	private PBDParticle[] _particles;
	private float _targetLinkDist = 0.0f;
	private Godot.Collections.Array<MultiMeshInstance3D> _multimeshInstances = new Godot.Collections.Array<MultiMeshInstance3D>();
	private Vector3 _axleLocal = Vector3.Right;
	private float _visualTrackPhase = 0.0f;
	private bool _isSimulating = false;
	private Vector2 _wheelCenter2D = Vector2.Zero;

	private Vector3[] _renderPoints;
	private Vector3[] _renderNormals;
	private float[] _cumulativeLengths;
	private int _anchorParticleIdx = -1;

	// Note: Reflection-based property access has been removed for performance and type safety.

	public override void _Ready()
	{
		_axleLocal = FlipAxle ? new Vector3(-1.0f, 0.0f, 0.0f) : new Vector3(1.0f, 0.0f, 0.0f);
		EnsureMultiMesh();

		if (!Engine.IsEditorHint())
		{
			CallDeferred(MethodName.InitPBDChain);
		}
	}

	private void EnsureMultiMesh()
	{
		// Clean up any existing multimesh instances from previous runs.
		foreach (Node child in GetChildren())
		{
			if (child is MultiMeshInstance3D mmi && mmi.Name.ToString().StartsWith("TrackMultiMesh_"))
			{
				child.QueueFree();
			}
		}
		_multimeshInstances.Clear();

		if (TrackLinkMeshes == null || TrackLinkMeshes.Count == 0) return;

		// Create a new MultiMeshInstance3D for each mesh type.
		for (int i = 0; i < TrackLinkMeshes.Count; i++)
		{
			var mmi = new MultiMeshInstance3D { Name = "TrackMultiMesh_" + i };
			AddChild(mmi);
			_multimeshInstances.Add(mmi);
		}
	}

	private void InitPBDChain()
	{
		var wheels = GetAllWheelsData();
		if (wheels.Length < 2 || FixedLinkCount < 10) return;

		// 1. Create an initial circular arrangement of particles around the wheels.
		Vector2 center = Vector2.Zero;
		float maxR = 0.0f;
		foreach (var w in wheels) center += w.Pos;
		center /= wheels.Length;
		foreach (var w in wheels) maxR = Mathf.Max(maxR, center.DistanceTo(w.Pos) + w.R);

		float initRadius = maxR * 1.5f;
		_particles = new PBDParticle[FixedLinkCount];
		for (int i = 0; i < FixedLinkCount; i++)
		{
			float angle = ((float)i / FixedLinkCount) * Mathf.Tau;
			Vector2 pos = center + new Vector2(Mathf.Cos(angle), Mathf.Sin(angle)) * initRadius;
			_particles[i] = new PBDParticle { Pos = pos, PrevPos = pos };
		}

		// 2. Calculate the target distance between each link based on an approximate perimeter.
		var sp = wheels[0]; // Sprocket
		var id = wheels[1]; // Idler
		float approxPerimeter = (sp.Pos.DistanceTo(id.Pos) * TrackPerimeterMultiplier) + Mathf.Pi * (sp.R + id.R) + TrackSlackLength;
		_targetLinkDist = approxPerimeter / FixedLinkCount;

		// 3. Run a pre-simulation relaxation loop to conform the particle chain to the wheels.
		float tempLinkDist = (initRadius * Mathf.Tau) / FixedLinkCount;
		for (int iter = 0; iter < 200; iter++)
		{
			// Gradually converge to the target link distance.
			tempLinkDist = Mathf.Lerp(tempLinkDist, _targetLinkDist, 0.05f);

			// Distance constraints
			for (int i = 0; i < FixedLinkCount; i++)
			{
				int nextIdx = (i + 1) % FixedLinkCount;
				Vector2 delta = _particles[nextIdx].Pos - _particles[i].Pos;
				float d = delta.Length();
				if (d > 0.0001f)
				{
					float diff = (d - tempLinkDist) / d;
					Vector2 corr = delta * 0.5f * diff;
					_particles[i].Pos += corr;
					_particles[nextIdx].Pos -= corr;
				}
			}

			// Collision constraints
			for (int i = 0; i < FixedLinkCount; i++)
			{
				foreach (var w in wheels)
				{
					Vector2 toP = _particles[i].Pos - w.Pos;
					float dist2 = toP.LengthSquared();
					float r2 = w.R * w.R;
					if (dist2 < r2 && dist2 > 0.0001f)
					{
						_particles[i].Pos += toP.Normalized() * (w.R - Mathf.Sqrt(dist2));
					}
				}
			}
		}

		for (int i = 0; i < FixedLinkCount; i++)
		{
			_particles[i].PrevPos = _particles[i].Pos;
		}
		_isSimulating = true;

		// 4. Find the particle closest to the top of the sprocket to act as a rigid anchor.
		Vector2 targetPos = sp.Pos + new Vector2(0, sp.R);
		float minDist = 99999.0f;
		for (int i = 0; i < FixedLinkCount; i++)
		{
			float d = _particles[i].Pos.DistanceTo(targetPos);
			if (d < minDist)
			{
				minDist = d;
				_anchorParticleIdx = i;
			}
		}
	}

	public override void _PhysicsProcess(double delta)
	{
		if (Engine.IsEditorHint() || !_isSimulating) return;
		StepPBDSimulation((float)delta);
	}

	public override void _Process(double delta)
	{
		if (Engine.IsEditorHint() || !_isSimulating) return;

		if (TrackComponent != null)
		{
			float currentActualSpacing = _targetLinkDist;
			if (_cumulativeLengths != null && _cumulativeLengths.Length > 0)
			{
				currentActualSpacing = _cumulativeLengths[_cumulativeLengths.Length - 1] / FixedLinkCount;
			}

			float movedLinks = (TrackComponent.TrackSurfaceVel * (float)delta) / Mathf.Max(currentActualSpacing, 0.001f);
			_visualTrackPhase += movedLinks;

			// Core Fix: The phase now wraps around the total number of links.
			// This ensures the visual track motion is smooth over a full revolution,
			// preventing the phase from resetting frequently, which would cause visual jitter.
			_visualTrackPhase = Mathf.PosMod(_visualTrackPhase, FixedLinkCount);
		}

		UpdateMultiMesh();
	}

	private void StepPBDSimulation(float dt)
	{
		int n = _particles.Length;
		WheelData[] wheels = GetAllWheelsData();

		_wheelCenter2D = Vector2.Zero;
		foreach (var w in wheels) _wheelCenter2D += w.Pos;
		if (wheels.Length > 0) _wheelCenter2D /= wheels.Length;

		// 1. Verlet Integration
		Vector2 gravityVec = new Vector2(0, -ParticleGravity * dt * dt);
		for (int i = 0; i < n; i++)
		{
			Vector2 vel = _particles[i].Pos - _particles[i].PrevPos;
			_particles[i].PrevPos = _particles[i].Pos;
			_particles[i].Pos += vel * TrackVelocityDamping + gravityVec;
		}

		float bendTarget = _targetLinkDist * 1.95f;

		// 2. Main solver loop for constraints
		for (int iter = 0; iter < SolverIterations; iter++)
		{
			// A. Bending Stiffness Constraint (constrains distance between i and i+2)
			if (TrackBendingStiffness > 0.0f)
			{
				for (int i = 0; i < n; i++)
				{
					int next2Idx = (i + 2) % n;
					Vector2 delta = _particles[next2Idx].Pos - _particles[i].Pos;
					float dist = delta.Length();
					if (dist < bendTarget && dist > 0.0001f)
					{
						float diff = (dist - bendTarget) / dist;
						Vector2 corr = delta * 0.5f * diff * TrackBendingStiffness;
						_particles[i].Pos += corr;
						_particles[next2Idx].Pos -= corr;
					}
				}
			}

			// B. Distance Constraint (maintains fixed length between adjacent particles)
			for (int i = 0; i < n; i++)
			{
				int nextIdx = (i + 1) % n;
				Vector2 delta = _particles[nextIdx].Pos - _particles[i].Pos;
				float dist = delta.Length();
				if (dist > 0.0001f)
				{
					float diff = (dist - _targetLinkDist) / dist;
					Vector2 corr = delta * 0.5f * diff;
					_particles[i].Pos += corr;
					_particles[nextIdx].Pos -= corr;
				}
			}

			// C. Collision Resolution (with wheels)
			for (int i = 0; i < n; i++)
			{
				for (int wIdx = 0; wIdx < wheels.Length; wIdx++)
				{
					ref WheelData w = ref wheels[wIdx];
					Vector2 toP = _particles[i].Pos - w.Pos;
					float dist2 = toP.LengthSquared();
					float r2 = w.R * w.R;

					if (dist2 < r2 && dist2 > 0.0001f)
					{
						float dist = Mathf.Sqrt(dist2);
						float penetration = w.R - dist;
						Vector2 pushDir = toP / dist; // Normal direction, always pushes outward

						_particles[i].Pos += pushDir * penetration;

						// Accumulate force to apply back to the physics wheel
						if (w.PhysNode != null)
						{
							float verticalPush = -pushDir.Y * penetration;
							if (verticalPush > 0)
								w.AppliedForce += verticalPush;
						}

						// Core Fix: Preserve tangential velocity to prevent sticking.
						// The previous implementation incorrectly cancelled all velocity, causing particles to snag on wheels.
						// This correct approach only cancels the normal velocity component (movement into the wheel),
						// allowing the particle to slide smoothly along the wheel's surface.
						Vector2 movement = _particles[i].Pos - _particles[i].PrevPos;
						float normalVel = movement.Dot(pushDir);
						if (normalVel < 0) // Only act if the particle is moving into the wheel
						{
							_particles[i].PrevPos += pushDir * normalVel;
						}
					}

					// Core Fix: Soften the virtual ground plane for grounded wheels.
					// The previous hard cutoff created a sharp, unnatural kink at the boundary.
					// This now uses a smooth blend to transition the track to a flat ground plane.
					if (w.PhysNode != null && w.PhysNode.IsGrounded)
					{
						float absX = Mathf.Abs(toP.X);
						float flatZone = w.R * 0.85f; // Widen the flat area under the wheel
						if (absX < flatZone)
						{
							float groundY = w.Pos.Y - w.R;
							if (_particles[i].Pos.Y < groundY)
							{
								// Use a smooth blend to transition to the ground level, preventing sudden snaps.
								float blend = Mathf.Clamp((flatZone - absX) / (w.R * 0.3f), 0.0f, 1.0f);
								float targetY = Mathf.Lerp(_particles[i].Pos.Y, groundY, blend);

								_particles[i].Pos.Y = targetY;
								// Also adjust previous position to prevent bouncing on the next frame.
								if (_particles[i].PrevPos.Y > targetY)
									_particles[i].PrevPos.Y = targetY;
							}
						}
					}
				}
			}

			// D. Anchor Constraint (pin one particle to the top of the sprocket)
			if (_anchorParticleIdx >= 0 && wheels.Length > 0)
			{
				Vector2 anchorPos = wheels[0].Pos + new Vector2(0, wheels[0].R);
				_particles[_anchorParticleIdx].Pos = anchorPos;
			}
		}

		// 3. Feedback forces to the physics layer
		foreach (var w in wheels)
		{
			if (w.PhysNode != null)
			{
				float targetForce = w.AppliedForce * TensionFeedbackMultiplier;
				float currentTension = w.PhysNode.AppliedDownwardTension;
				// Lerp for stability, preventing sudden force spikes.
				w.PhysNode.AppliedDownwardTension = Mathf.Lerp(currentTension, targetForce, 0.2f);
			}
		}
	}

	private WheelData[] GetAllWheelsData()
	{
		var wheelList = new System.Collections.Generic.List<WheelData>();

		void AddWheel(MMTTankWheelVisualizer vis)
		{
			if (vis == null) return;
			Vector2 pos = GetWheelPos(vis);
			float r = vis.WheelRadius + TrackThicknessOffset;
			MMTRoadWheelComponent phys = vis.PhysicsRoadWheel;

			wheelList.Add(new WheelData { Pos = pos, R = r, PhysNode = phys, AppliedForce = 0f });
		}

		AddWheel(SprocketVisual);
		AddWheel(IdlerVisual);
		foreach (var rw in RoadWheelsVisual) AddWheel(rw);

		return wheelList.ToArray();
	}

	private Vector2 GetWheelPos(MMTTankWheelVisualizer vis)
	{
		if (!IsInstanceValid(vis)) return Vector2.Zero;

		Vector3 hubWorldPos;
		MMTRoadWheelComponent physNode = vis.PhysicsRoadWheel;

		if (physNode != null)
		{
			// At runtime, calculate the true world position considering suspension travel.
			Transform3D gtf = physNode.GlobalTransform;
			Vector3 down = -gtf.Basis.Y.Normalized();

			float restLength = physNode.RestLength;
			float comp = physNode.CurrentCompression;
			float visualY = vis.VisualYOffset;

			float travel = restLength * (1.0f - comp);
			hubWorldPos = gtf.Origin + down * travel + gtf.Basis.Y * visualY;
		}
		else
		{
			// Fallback for editor or non-physical wheels: use the HubNode's position.
			Node3D hub = vis.HubNode != null ? vis.HubNode : vis;
			hubWorldPos = hub.GlobalPosition;
		}

		// Project the 3D world position into the 2D simulation plane.
		Vector3 localPos = ToLocal(hubWorldPos);
		return new Vector2(-localPos.Z, localPos.Y);
	}

	private void BakeRenderCurve()
	{
		int n = _particles.Length;
		if (_renderPoints == null || _renderPoints.Length != n + 1)
		{
			_renderPoints = new Vector3[n + 1];
			_renderNormals = new Vector3[n + 1];
			_cumulativeLengths = new float[n + 1];
		}

		float localX = 0.0f;
		if (IsInstanceValid(SprocketVisual))
		{
			Node3D hub = SprocketVisual.HubNode != null ? SprocketVisual.HubNode : SprocketVisual;
			localX = ToLocal(hub.GlobalPosition).X;
		}

		// Core Fix: Bind the curve's origin to the rigid anchor particle.
		// This ensures that arcDist = 0 always corresponds to the top of the sprocket,
		// eliminating global track jitter caused by minor PBD particle sliding.
		int anchor = _anchorParticleIdx >= 0 ? _anchorParticleIdx : 0;

		for (int i = 0; i < n + 1; i++)
		{
			// Perform circular sampling starting from the anchor point.
			int idx = (i + anchor) % n;
			int prevIdx = (idx - 1 + n) % n;
			int nextIdx = (idx + 1) % n;

			Vector2 p0 = _particles[idx].Pos;
			Vector2 pPrev = _particles[prevIdx].Pos;
			Vector2 pNext = _particles[nextIdx].Pos;

			_renderPoints[i] = new Vector3(localX, p0.Y, -p0.X);

			Vector2 tangent2D = (pNext - pPrev).Normalized();
			Vector2 normal2D = new Vector2(tangent2D.Y, -tangent2D.X);

			_renderNormals[i] = new Vector3(0, normal2D.Y, -normal2D.X).Normalized();
		}

		// Pre-calculate cumulative lengths for efficient curve sampling.
		_cumulativeLengths[0] = 0.0f;
		float acc = 0.0f;
		for (int i = 1; i < n + 1; i++)
		{
			acc += _renderPoints[i - 1].DistanceTo(_renderPoints[i]);
			_cumulativeLengths[i] = acc;
		}
	}

	private void SampleCurve(float arcDist, out Vector3 outPos, out Vector3 outNormal, out Vector3 outTangent)
	{
		float total = _cumulativeLengths[_cumulativeLengths.Length - 1];
		if (total <= 0.001f)
		{
			outPos = Vector3.Zero;
			outNormal = Vector3.Up;
			outTangent = Vector3.Forward;
			return;
		}

		float d = Mathf.PosMod(arcDist, total);

		// Binary search to find the segment containing the target distance.
		int lo = 0;
		int hi = _renderPoints.Length - 1;
		while (lo < hi - 1)
		{
			int mid = (lo + hi) / 2;
			if (_cumulativeLengths[mid] <= d) lo = mid;
			else hi = mid;
		}

		Vector3 p0 = _renderPoints[lo];
		Vector3 p1 = _renderPoints[hi];
		Vector3 n0 = _renderNormals[lo];
		Vector3 n1 = _renderNormals[hi];

		float sl = p0.DistanceTo(p1);
		float t = sl > 0.0001f ? Mathf.Clamp((d - _cumulativeLengths[lo]) / sl, 0.0f, 1.0f) : 0.0f;

		// Interpolate position, normal, and tangent.
		outPos = p0.Lerp(p1, t);
		outNormal = n0.Slerp(n1, t).Normalized();
		outTangent = sl > 0.0001f ? (p1 - p0).Normalized() : Vector3.Forward;
	}

	public void UpdateMultiMesh()
	{
		if (!_isSimulating || _particles == null || _particles.Length < 2 || TrackLinkMeshes.Count == 0) return;
		BakeRenderCurve();
		float rawTotalLen = _cumulativeLengths[_cumulativeLengths.Length - 1];
		if (rawTotalLen < 0.01f) return;

		float actualSpacing = rawTotalLen / FixedLinkCount;
		int meshCount = TrackLinkMeshes.Count;
		Basis offsetBasis = Basis.FromEuler(MeshRotationOffsetDeg * (Mathf.Pi / 180.0f));

		// Ensure MultiMesh instances are configured correctly.
		for (int i = 0; i < meshCount; i++)
		{
			MultiMeshInstance3D mmi = _multimeshInstances[i];
			MultiMesh mm = mmi.Multimesh;

			if (!IsInstanceValid(mm) || mm.Mesh != TrackLinkMeshes[i])
			{
				mm = new MultiMesh();
				mm.TransformFormat = MultiMesh.TransformFormatEnum.Transform3D;
				mm.Mesh = TrackLinkMeshes[i];
				mmi.Multimesh = mm;
			}

			int expectedCount = FixedLinkCount / meshCount;
			if (i < FixedLinkCount % meshCount) expectedCount++;

			if (mm.InstanceCount != expectedCount)
				mm.InstanceCount = expectedCount;
		}

		int[] subIndices = new int[meshCount];

		// Core Fix: Consistent Instance Mapping.
		// Each instance `i` is now mapped to a continuous position on the curve based on `_visualTrackPhase`.
		for (int i = 0; i < FixedLinkCount; i++)
		{
			// Calculate the continuous index on the curve for this specific instance 'i'.
			float continuousIndex = i - _visualTrackPhase;

			// Sample the curve at the start and end points of the current link.
			float param0 = Mathf.PosMod(continuousIndex, FixedLinkCount) * actualSpacing;
			float param1 = Mathf.PosMod(continuousIndex + 1.0f, FixedLinkCount) * actualSpacing;

			SampleCurve(param0, out Vector3 p0, out Vector3 n0, out Vector3 t0);
			SampleCurve(param1, out Vector3 p1, out Vector3 n1, out Vector3 t1);

			Vector3 center = LinkPivotType == 1 ? p0 : (p0 + p1) * 0.5f;

			// Construct the basis for the track link's transform.
			Vector3 zAxis = (p1 - p0).Normalized();
			if (zAxis.IsZeroApprox()) zAxis = t0;

			Vector3 xAxis = _axleLocal;
			Vector3 yAxis = zAxis.Cross(xAxis).Normalized();

			if (yAxis.IsZeroApprox()) yAxis = Vector3.Up;

			Basis finalBasis = new Basis(xAxis, yAxis, zAxis) * offsetBasis;

			// New Logic: Track Link Gap and Size Fitting
			if (EnablePitchAdjustment)
			{
				float finalScaleZ = TrackGapScale;

				// [Auto-Fit] If the original mesh pitch is provided, automatically scale the mesh
				// to match the current physical spacing calculated by the PBD simulation.
				if (DesignedMeshPitch > 0.001f)
				{
					finalScaleZ *= actualSpacing / DesignedMeshPitch;
				}

				// Apply independent scaling on the Z-axis (the track's forward direction).
				finalBasis = finalBasis.ScaledLocal(new Vector3(1.0f, 1.0f, finalScaleZ));

				// [Offset] If a positional offset on the Z-axis is needed (e.g., model pivot isn't centered).
				if (Mathf.Abs(PivotOffsetZ) > 0.001f)
				{
					// Move along the track link's local forward direction.
					center += finalBasis.Z.Normalized() * PivotOffsetZ;
				}
			}

			Transform3D finalTransform = new Transform3D(finalBasis, center);

			// Write the transform to its dedicated multimesh and sub-index.
			int meshIdx = i % meshCount;
			int currentSubIdx = subIndices[meshIdx];

			MultiMesh targetMm = _multimeshInstances[meshIdx].Multimesh;
			targetMm.SetInstanceTransform(currentSubIdx, finalTransform);

			subIndices[meshIdx]++;
		}
	}
}
