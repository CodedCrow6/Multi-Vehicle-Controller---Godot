// res://vehicle/MMTT34DebugDisplay.cs
using Godot;
using System;
using System.Collections.Generic;

public partial class MMTT34DebugDisplay : Control
{
	#region Bitmasks
	// Bitmasks for 2D debug panel sections.
	private const int SECTION_VEHICLE      = 1 << 0;
	private const int SECTION_INPUT        = 1 << 1;
	private const int SECTION_ENGINE       = 1 << 2;
	private const int SECTION_GEARBOX      = 1 << 3;
	private const int SECTION_DIFFERENTIAL = 1 << 4;
	private const int SECTION_TRACKS       = 1 << 5;

	// Bitmasks for 3D visualization elements.
	// This follows a layered design, aligned with the VIZ_* constants from the helicopter implementation.
	private const int VIZ_RAYS         = 1 << 0; // Individual suspension rays (hit/miss).
	private const int VIZ_NORMALS      = 1 << 1; // Contact surface normals.
	private const int VIZ_SPRING       = 1 << 2; // Suspension spring force arrows.
	private const int VIZ_FRICTION     = 1 << 3; // Combined friction force arrows.
	private const int VIZ_CONTACT_ZONE = 1 << 4; // Weighted average contact point (sphere).
	private const int VIZ_WHEEL_POS    = 1 << 5; // Nominal road wheel positions (spheres).
	private const int VIZ_TRACK_VEL    = 1 << 6; // Track surface velocity arrows.
	private const int VIZ_CHASSIS      = 1 << 7; // Chassis coordinate system + center of mass.
	#endregion

	#region Export Properties
	[ExportGroup("2D Panel")]
	[Export(PropertyHint.Flags, "Vehicle:1,Input:2,Engine:4,Gearbox:8,Differential:16,Tracks:32")]
	public int DisplaySections { get; set; } = 63;

	[Export] public float UpdateInterval { get; set; } = 0.05f;
	[Export] public int   FontSize       { get; set; } = 16;
	[Export] public int   PanelMargin    { get; set; } = 16;

	[ExportGroup("3D Visualization")]
	[Export(PropertyHint.Flags, "Rays:1,Normals:2,SpringForce:4,Friction:8,ContactZone:16,WheelPos:32,TrackVel:64,Chassis:128")]
	public int VizSections { get; set; } = 255; // Default to all on; disable as needed during debugging.

	// Scales force in Newtons to arrow length in meters.
	[Export] public float SpringForceScale  { get; set; } = 0.000015f;
	// Scales force in Newtons to arrow length in meters.
	[Export] public float FrictionScale     { get; set; } = 0.000030f;
	// Scales velocity in m/s to arrow length in meters.
	[Export] public float TrackVelScale     { get; set; } = 0.30f;
	[Export] public float ChassisAxisLen    { get; set; } = 2.5f;

	[ExportGroup("2D Colors")]
	[Export] public Color ColorHeader  { get; set; } = Colors.Yellow;
	[Export] public Color ColorGood    { get; set; } = Colors.LimeGreen;
	[Export] public Color ColorWarning { get; set; } = Colors.Orange;
	[Export] public Color ColorBad     { get; set; } = Colors.Red;
	[Export] public Color ColorAccent  { get; set; } = Colors.Cyan;
	[Export] public Color BackgroundColor { get; set; } = new Color(0.03f, 0.03f, 0.08f, 0.88f);

	[ExportGroup("3D Colors")]
	[Export] public Color Col3dRayHit      { get; set; } = new Color(0.2f,  1.0f,  0.3f,  0.9f);
	[Export] public Color Col3dRayMiss     { get; set; } = new Color(0.6f,  0.15f, 0.15f, 0.4f);
	[Export] public Color Col3dNormal      { get; set; } = new Color(0.3f,  0.9f,  1.0f,  0.85f);
	[Export] public Color Col3dSpring      { get; set; } = new Color(1.0f,  0.9f,  0.1f,  1.0f);
	[Export] public Color Col3dFriction    { get; set; } = new Color(1.0f,  0.35f, 0.1f,  1.0f);
	[Export] public Color Col3dContact     { get; set; } = new Color(1.0f,  1.0f,  0.0f,  0.75f);
	[Export] public Color Col3dWheelLeft   { get; set; } = new Color(0.9f,  0.5f,  0.1f,  0.9f);
	[Export] public Color Col3dWheelRight  { get; set; } = new Color(0.2f,  0.85f, 0.4f,  0.9f);
	[Export] public Color Col3dTrackVelL   { get; set; } = new Color(1.0f,  0.6f,  0.0f,  1.0f);
	[Export] public Color Col3dTrackVelR   { get; set; } = new Color(0.0f,  0.9f,  0.6f,  1.0f);
	[Export] public Color Col3dXAxis       { get; set; } = new Color(1.0f,  0.2f,  0.2f,  0.9f);
	[Export] public Color Col3dYAxis       { get; set; } = new Color(0.2f,  1.0f,  0.2f,  0.9f);
	[Export] public Color Col3dZAxis       { get; set; } = new Color(0.2f,  0.4f,  1.0f,  0.9f);
	[Export] public Color Col3dCoM         { get; set; } = new Color(1.0f,  0.2f,  0.2f,  1.0f);
	#endregion

	#region Internal State
	private Node          _tank;
	private float         _accumulator     = 0.0f;
	private RichTextLabel _richLabel;
	private int           _availableMask   = 0;
	private int           _effectiveMask   = 0;
	private bool          _sectionsDetected = false;
	#endregion

	#region Initialization
	public override void _Ready()
	{
		_tank = GetParent<Node>();
		if (_tank == null || !_tank.HasMethod("get_debug_info"))
		{
			GD.PushError("[MMTDebug] Parent node must implement get_debug_info().");
			QueueFree();
			return;
		}
		CreateUI();
		SetAnchorsAndOffsetsPreset(LayoutPreset.TopLeft);
		Position = new Vector2(PanelMargin, PanelMargin);
	}

	private void DetectAvailableSections()
	{
		_availableMask  = SECTION_VEHICLE | SECTION_INPUT;
		if (TryGetChildNode("engine",     "GetDebugInfo")) _availableMask |= SECTION_ENGINE;
		if (TryGetChildNode("gearbox",    "GetDebugInfo")) _availableMask |= SECTION_GEARBOX;
		if (TryGetChildNode("track_diff", "GetDebugInfo")) _availableMask |= SECTION_DIFFERENTIAL;
		bool hasL = TryGetChildNode("left_track",  "GetDebugInfo");
		bool hasR = TryGetChildNode("right_track", "GetDebugInfo");
		if (hasL || hasR)
		{
			_availableMask |= SECTION_TRACKS;
		}
		else
		{
			GD.PushWarning("[MMTDebug] 'left_track' or 'right_track' is not assigned or lacks a GetDebugInfo method.");
		}
	}

	private bool TryGetChildNode(string propertyName, string methodName)
	{
		Variant variant = _tank.Get(propertyName);
		if (variant.VariantType == Variant.Type.Nil) return false;
		var node = variant.As<Node>();
		return node != null && node.HasMethod(methodName);
	}

	private void CreateUI()
	{
		var panel  = new PanelContainer();
		var margin = new MarginContainer();
		_richLabel = new RichTextLabel();
		AddChild(panel);
		panel.AddChild(margin);
		margin.AddChild(_richLabel);
		var style = new StyleBoxFlat { BgColor = BackgroundColor };
		style.SetCornerRadiusAll(8);
		panel.AddThemeStyleboxOverride("panel", style);
		_richLabel.BbcodeEnabled = true;
		_richLabel.FitContent    = true;
		_richLabel.AutowrapMode  = TextServer.AutowrapMode.Off;
		_richLabel.AddThemeFontSizeOverride("normal_font_size", FontSize);
		_richLabel.AddThemeConstantOverride("line_separation", 6);
		margin.AddThemeConstantOverride("margin_left",   14);
		margin.AddThemeConstantOverride("margin_top",    12);
		margin.AddThemeConstantOverride("margin_right",  18);
		margin.AddThemeConstantOverride("margin_bottom", 12);
	}
	#endregion

	#region Main Loop
	public override void _Process(double delta)
	{
		if (_tank == null) return;

		if (!_sectionsDetected)
		{
			DetectAvailableSections();
			_sectionsDetected = true;
		}

		// 3D drawing is performed every frame to ensure smooth visualization.
		Draw3D();

		// 2D text panel is updated on a throttled timer to save performance.
		_accumulator += (float)delta;
		if (_accumulator >= UpdateInterval)
		{
			_accumulator = 0.0f;
			UpdateDebugText();
		}
	}
	#endregion

	#region 3D Visualization
	private void Draw3D()
	{
		if (!Engine.HasSingleton("DebugDraw3D")) return;

		if ((VizSections & VIZ_CHASSIS)      != 0) DrawChassis();
		if ((VizSections & VIZ_WHEEL_POS)    != 0 ||
			(VizSections & VIZ_RAYS)         != 0 ||
			(VizSections & VIZ_NORMALS)      != 0 ||
			(VizSections & VIZ_SPRING)       != 0 ||
			(VizSections & VIZ_FRICTION)     != 0 ||
			(VizSections & VIZ_CONTACT_ZONE) != 0)
		{
			DrawAllTracks();
		}
		if ((VizSections & VIZ_TRACK_VEL) != 0) DrawTrackVelocities();
	}

	private void DrawChassis()
	{
		var tankBody = _tank as RigidBody3D;
		if (tankBody == null) return;

		var origin = tankBody.GlobalPosition;
		var basis  = tankBody.GlobalTransform.Basis;

		DrawArrow(origin, origin + basis.X *  ChassisAxisLen, Col3dXAxis, 0.12f);
		DrawArrow(origin, origin + basis.Y *  ChassisAxisLen, Col3dYAxis, 0.12f);
		DrawArrow(origin, origin - basis.Z *  ChassisAxisLen, Col3dZAxis, 0.12f);

		var comLocal = tankBody.CenterOfMass;
		var comWorld = tankBody.GlobalTransform * comLocal;
		DrawSphere(comWorld, 0.18f, Col3dCoM);
		DrawLine(origin, comWorld, new Color(Col3dCoM, 0.5f));
	}

	private void DrawAllTracks()
	{
		DrawTrackWheels("left_track",  Col3dWheelLeft,  Col3dTrackVelL);
		DrawTrackWheels("right_track", Col3dWheelRight, Col3dTrackVelR);
	}

	/// <summary>
	/// Draws all visualization elements for the wheels of a single track assembly.
	/// </summary>
	/// <param name="propName">The name of the exported property on the tank body node (e.g., "left_track").</param>
	/// <param name="wheelColor">The base color for this side's wheel visualizations.</param>
	private void DrawTrackWheels(string propName, Color wheelColor, Color velColor)
	{
		var trackNode = _tank.Get(propName).As<Node>();
		// Data is fetched by calling a C# method (PascalCase) via Godot's string-based call system.
		if (trackNode == null || !trackNode.HasMethod("GetAllWheelVizData")) return;

		var allVizData = trackNode.Call("GetAllWheelVizData").As<Godot.Collections.Array>();

		foreach (Variant entry in allVizData)
		{
			var wvd = entry.As<Godot.Collections.Dictionary>();
			if (wvd == null || wvd.Count == 0) continue;
			DrawSingleWheel(wvd, wheelColor);
		}
	}

	private void DrawSingleWheel(Godot.Collections.Dictionary wvd, Color wheelColor)
	{
		var   suspTopPos  = GetVec(wvd, "suspension_top_pos");
		var   hubPos      = GetVec(wvd, "wheel_hub_pos");
		float radius      = GetValue(wvd, "wheel_radius", 0.4f);
		bool  isGrounded  = GetValue(wvd, "is_grounded", false);
		var   avgHitPt    = GetVec(wvd, "avg_hit_point");
		var   avgNormal   = GetVec(wvd, "avg_normal");
		var   springForce = GetVec(wvd, "spring_force");
		var   frictionF   = GetVec(wvd, "friction_force");

		if ((VizSections & VIZ_WHEEL_POS) != 0)
		{
			DrawLine(suspTopPos, hubPos, new Color(Col3dSpring, 0.55f));
			// Use small spheres for attachment points to reduce visual clutter.
			DrawSphere(suspTopPos, 0.015f, new Color(wheelColor, 0.4f));
			DrawSphere(hubPos, 0.025f, new Color(wheelColor, isGrounded ? 0.9f : 0.35f));
			DrawWheelCircle(hubPos, radius, wvd, wheelColor, isGrounded);
		}

		if ((VizSections & VIZ_RAYS) != 0 && wvd.TryGetValue("rays", out var raysVar))
		{
			var rays = raysVar.As<Godot.Collections.Array>();
			foreach (Variant rayEntry in rays)
			{
				var   rayData = rayEntry.As<Godot.Collections.Dictionary>();
				var   origin  = GetVec(rayData, "origin");
				bool  didHit  = GetValue(rayData, "is_hit", false);

				if (didHit)
				{
					var   hitPos      = GetVec(rayData, "hit_pos");
					float compression = GetValue(rayData, "compression", 0.0f);
					float t           = Mathf.Clamp(compression / 0.15f, 0.0f, 1.0f);
					var   rayColor    = Col3dRayHit.Lerp(Col3dSpring, t);
					DrawLine(origin, hitPos, rayColor);
					DrawSphere(hitPos, 0.01f, rayColor); // Use tiny spheres for hit points.
				}
				else
				{
					var endPos = GetVec(rayData, "end");
					DrawLine(origin, endPos, Col3dRayMiss);
				}
			}
		}

		if (!isGrounded) return;

		if ((VizSections & VIZ_NORMALS) != 0 && avgNormal.LengthSquared() > 0.01f)
			DrawArrow(avgHitPt, avgHitPt + avgNormal * 0.3f, Col3dNormal, 0.05f);

		if ((VizSections & VIZ_CONTACT_ZONE) != 0)
			DrawSphere(avgHitPt, 0.035f, new Color(Col3dContact, 0.7f));

		if ((VizSections & VIZ_SPRING) != 0 && springForce.LengthSquared() > 1.0f)
			DrawArrow(avgHitPt, avgHitPt + springForce * SpringForceScale, Col3dSpring, 0.05f);

		if ((VizSections & VIZ_FRICTION) != 0 && frictionF.LengthSquared() > 1.0f)
			DrawArrow(avgHitPt, avgHitPt + frictionF * FrictionScale, Col3dFriction, 0.05f);
	}

	// Draws a "stadium" shape (two semi-circles connected by parallel lines)
	// to represent the track segment wrapped around a road wheel.
	private void DrawWheelCircle(Vector3 hubPos, float radius, Godot.Collections.Dictionary wvd, Color col, bool isGrounded)
	{
		Vector3 down    = GetValue(wvd, "wheel_down", Vector3.Down).Normalized();
		Vector3 forward = GetValue(wvd, "wheel_forward", Vector3.Forward).Normalized();
		Vector3 up      = -down;

		float trackRatio  = GetValue(wvd, "track_bridge_ratio", 1.0f);
		float flatHalfLen = Mathf.Max(0.0f, radius * (trackRatio - 1.0f));

		const int SEGMENTS = 16;
		Color circleCol = new Color(col, isGrounded ? 0.75f : 0.25f);

		// Front semi-circle
		Vector3 frontHub = hubPos + forward * flatHalfLen;
		Vector3 prevPtFront = frontHub - up * radius; // Start at the bottom
		for (int k = 1; k <= SEGMENTS; k++)
		{
			float angle = -Mathf.Pi / 2.0f + k * (Mathf.Pi / SEGMENTS);
			Vector3 pt = frontHub + forward * (Mathf.Cos(angle) * radius) + up * (Mathf.Sin(angle) * radius);
			DrawLine(prevPtFront, pt, circleCol);
			prevPtFront = pt;
		}

		// Rear semi-circle
		Vector3 rearHub = hubPos - forward * flatHalfLen;
		Vector3 prevPtRear = rearHub + up * radius; // Start at the top
		for (int k = 1; k <= SEGMENTS; k++)
		{
			float angle = Mathf.Pi / 2.0f + k * (Mathf.Pi / SEGMENTS);
			Vector3 pt = rearHub + forward * (Mathf.Cos(angle) * radius) + up * (Mathf.Sin(angle) * radius);
			DrawLine(prevPtRear, pt, circleCol);
			prevPtRear = pt;
		}

		// Connecting bridge segments
		DrawLine(frontHub + up * radius, rearHub + up * radius, circleCol);
		DrawLine(frontHub - up * radius, rearHub - up * radius, circleCol);
	}

	// Draws arrows indicating the surface velocity for each track.
	private void DrawTrackVelocities()
	{
		DrawTrackVelForSide("left_track",  Col3dTrackVelL);
		DrawTrackVelForSide("right_track", Col3dTrackVelR);
	}

	private void DrawTrackVelForSide(string propName, Color col)
	{
		var trackNode = _tank.Get(propName).As<Node>();
		if (trackNode == null) return;

		// Reading a C# property via its 'Get' accessor (PascalCase).
		float surfaceVel = trackNode.Get("TrackSurfaceVel").As<float>();
		if (Mathf.Abs(surfaceVel) < 0.05f) return;

		var tankBody = _tank as RigidBody3D;
		if (tankBody == null) return;

		var trackPos3D = trackNode.Get("GlobalPosition");
		if (trackPos3D.VariantType == Variant.Type.Nil) return;
		var trackWorldPos = trackPos3D.As<Vector3>();

		var fwd = -tankBody.GlobalTransform.Basis.Z;
		var arrowEnd = trackWorldPos + fwd * (surfaceVel * TrackVelScale);

		DrawArrow(trackWorldPos, arrowEnd, col, 0.10f);

		// Note: Velocity value labels could be drawn using DebugDraw3D's 3D text methods, if available.
	}
	#endregion

	#region DebugDraw3D Wrappers
	// Helper methods to call the DebugDraw3D singleton, avoiding repeated singleton lookups and call string creation.
	private static readonly StringName _singletonName = "DebugDraw3D";
	private static readonly StringName _fnDrawArrow   = "draw_arrow";
	private static readonly StringName _fnDrawLine    = "draw_line";
	private static readonly StringName _fnDrawSphere  = "draw_sphere";

	private void DrawArrow(Vector3 from, Vector3 to, Color color, float arrowSize = 0.1f)
	{
		Engine.GetSingleton(_singletonName).Call(_fnDrawArrow, from, to, color, arrowSize);
	}

	private void DrawLine(Vector3 from, Vector3 to, Color color)
	{
		Engine.GetSingleton(_singletonName).Call(_fnDrawLine, from, to, color);
	}

	private void DrawSphere(Vector3 pos, float radius, Color color)
	{
		Engine.GetSingleton(_singletonName).Call(_fnDrawSphere, pos, radius, color);
	}
	#endregion

	#region 2D Text Panel
	private void UpdateDebugText()
	{
		_effectiveMask = DisplaySections & _availableMask;
		var lines = new List<string>(32);
		var tankBody = _tank as RigidBody3D;
		if (tankBody == null) return;

		if ((_effectiveMask & SECTION_VEHICLE) != 0)
		{
			float speedKmh     = tankBody.LinearVelocity.Length() * 3.6f;
			float forwardSpeed = -tankBody.GlobalTransform.Basis.Z.Dot(tankBody.LinearVelocity);
			lines.Add($"[color=#{Hex(ColorHeader)}]=== VEHICLE ===[/color]");
			lines.Add($"Speed: [color=#{Hex(ColorGood)}]{speedKmh:F1} km/h[/color]  {FormatDirection(forwardSpeed)}");
			lines.Add("");
		}

		if ((_effectiveMask & SECTION_INPUT) != 0)
		{
			var tankInfo = _tank.Call("get_debug_info").As<Godot.Collections.Dictionary>();
			float throttle = GetValue(tankInfo, "throttle_input", 0.0f);
			float brake    = GetValue(tankInfo, "brake_input",    0.0f);
			float steer    = GetValue(tankInfo, "steer_input",    0.0f);
			lines.Add($"[color=#{Hex(ColorHeader)}]=== INPUT ===[/color]");
			lines.Add($"Thr: {FmtRatio(throttle, ColorGood)}  |  Steer: {FmtSigned(steer, ColorAccent, 0.05f)}  |  Brk: {FmtRatio(brake, ColorBad)}");
			lines.Add("");
		}

		if ((_effectiveMask & SECTION_ENGINE) != 0)
		{
			var engineNode = _tank.Get("engine").As<Node>();
			if (engineNode != null)
			{
				var info   = engineNode.Call("GetDebugInfo").As<Godot.Collections.Dictionary>();
				float rpm      = GetValue(info, "rpm",           0.0f);
				float maxRpm   = GetValue(info, "max_rpm",       1.0f);
				float torque   = GetValue(info, "output_torque", 0.0f);
				float throttle = GetValue(info, "throttle",      0.0f);
				lines.Add($"[color=#{Hex(ColorHeader)}]=== ENGINE ===[/color]");
				lines.Add($"RPM: {FmtRpm(rpm, maxRpm)}  |  Torque: {torque:F0} Nm");
				lines.Add($"Throttle: {FmtRatio(throttle, ColorGood)}");
				lines.Add("");
			}
		}

		if ((_effectiveMask & SECTION_GEARBOX) != 0)
		{
			var gearboxNode = _tank.Get("gearbox").As<Node>();
			if (gearboxNode != null)
			{
				var info = gearboxNode.Call("GetDebugInfo").As<Godot.Collections.Dictionary>();
				bool  isAuto    = GetValue(info, "is_automatic", true);
				float shiftTime = GetValue(info, "shift_timer", 0.0f);
				int   gearIndex = GetValue(info, "current_gear_index", 1);
				float clutch    = GetValue(info, "clutch_engagement", 1.0f);

				string shifting = shiftTime > 0.0f
					? $" [color=#{Hex(ColorWarning)}][SHIFTING {shiftTime:F2}s][/color]" : "";
				lines.Add($"[color=#{Hex(ColorHeader)}]=== GEARBOX ===[/color]");
				lines.Add($"Mode: {(isAuto ? "AUTO" : "MANUAL")}  |  Gear: [color=white]{FmtGear(gearIndex)}[/color]  |  Clutch: {clutch:F2}{shifting}");
				lines.Add("");
			}
		}

		if ((_effectiveMask & SECTION_DIFFERENTIAL) != 0)
		{
			var diffNode = _tank.Get("track_diff").As<Node>();
			if (diffNode != null)
			{
				var info = diffNode.Call("GetDebugInfo").As<Godot.Collections.Dictionary>();
				float steer = GetValue(info, "steer_input", 0.0f);
				string mode = GetValue(info, "mode", "unknown");
				lines.Add($"[color=#{Hex(ColorHeader)}]=== DIFFERENTIAL ===[/color]");
				lines.Add($"Steer(phys): {FmtSigned(steer, ColorAccent, 0.05f)}  |  Mode: {FmtDiffMode(mode)}");
				lines.Add("");
			}
		}

		if ((_effectiveMask & SECTION_TRACKS) != 0)
		{
			lines.Add($"[color=#{Hex(ColorHeader)}]=== TRACKS ===[/color]");
			var trackDefs = new (string Prop, string Label)[]
			{
				("left_track",  $"[color=#{Hex(ColorWarning)}]LEFT :[/color]"),
				("right_track", $"[color=#{Hex(ColorGood)}]RIGHT:[/color]"),
			};
			foreach (var (prop, lbl) in trackDefs)
			{
				var trackNode = _tank.Get(prop).As<Node>();
				if (trackNode == null) continue;
				var info = trackNode.Call("GetDebugInfo").As<Godot.Collections.Dictionary>();
				float rpm         = GetValue(info, "rpm", 0.0f);
				float surfaceVel  = GetValue(info, "surface_vel", 0.0f);
				float driveTorque = GetValue(info, "drive_torque", 0.0f);
				float loadTorque  = GetValue(info, "load_torque", 0.0f);
				float steerBrake  = GetValue(info, "steer_brake_pending", 0.0f);
				int   gndWheels   = GetValue(info, "grounded_wheels", 0);
				int   totalWheels = GetValue(info, "total_wheels", 0);

				Color rpmColor = Mathf.Abs(rpm) > 50.0f ? ColorGood : ColorWarning;
				string steerBrakeStr = $"[color=#{HexCond(steerBrake > 1000.0f, ColorBad, "gray")}]{steerBrake:F0} Nm[/color]";
				string gripStr = FmtGrip(gndWheels, totalWheels);

				lines.Add($"{lbl} RPM: [color=#{Hex(rpmColor)}]{rpm,6:F0}[/color]" +
						   $" | Vel: {surfaceVel,+6:F2} m/s | Grip: {gripStr}");
				lines.Add($"       Drive: {driveTorque,7:F0} Nm | Load: {loadTorque,7:F0} Nm | SteerBrk: {steerBrakeStr}");
			}
		}

		_richLabel.Text = string.Join("\n", lines);
	}
	#endregion

	#region Helpers
	private static T GetValue<[MustBeVariant] T>(Godot.Collections.Dictionary dict, string key, T defaultValue)
		=> dict.TryGetValue(key, out Variant v) ? v.As<T>() : defaultValue;

	private static Vector3 GetVec(Godot.Collections.Dictionary dict, string key)
		=> dict.TryGetValue(key, out Variant v) ? v.As<Vector3>() : Vector3.Zero;

	private string Hex(Color c) => c.ToHtml(false);

	private string HexCond(bool isTrue, Color trueColor, string falseColorName)
		=> isTrue ? trueColor.ToHtml(false) : new Color(falseColorName).ToHtml(false);

	private string FormatDirection(float forwardSpeed)
		=> forwardSpeed >= 0.0f
			? $"[color=#{Hex(ColorGood)}]▶ FWD[/color]"
			: $"[color=#{Hex(ColorWarning)}]◀ REV[/color]";

	private string FmtSigned(float value, Color highlightColor, float threshold)
		=> $"[color=#{HexCond(Mathf.Abs(value) > threshold, highlightColor, "gray")}]{value:+0.00}[/color]";

	private string FmtRatio(float value, Color highlightColor)
		=> $"[color=#{HexCond(value > 0.01f, highlightColor, "gray")}]{value:F2}[/color]";

	private string FmtRpm(float rpm, float maxRpm)
	{
		float ratio = maxRpm > 0.0f ? rpm / maxRpm : 0.0f;
		Color c = ratio > 0.90f ? ColorBad : ratio > 0.75f ? ColorWarning : ColorGood;
		return $"[color=#{Hex(c)}]{rpm:F0}[/color] / {maxRpm:F0}";
	}

	private string FmtGear(int index)
	{
		string[] names = { "R", "N", "1", "2", "3", "4", "5" };
		return index >= 0 && index < names.Length ? names[index] : $"?({index})";
	}

	private string FmtDiffMode(string mode)
	{
		Color c = mode switch { "left_turn" => ColorWarning, "right_turn" => ColorAccent, _ => ColorGood };
		return $"[color=#{Hex(c)}]{mode.ToUpper()}[/color]";
	}

	private string FmtGrip(int grounded, int total)
	{
		if (total <= 0) return $"[color=gray]?/?[/color]";
		float ratio = (float)grounded / total;
		Color c = ratio >= 0.8f ? ColorGood : ratio >= 0.4f ? ColorWarning : ColorBad;
		return $"[color=#{Hex(c)}]{grounded}/{total}[/color]";
	}
	#endregion
}
