using Godot;

/// <summary>
/// Simulates a gearbox for a vehicle drivetrain.
/// Handles automatic/manual shifting, clutch engagement, and specialized logic for heavy vehicles.
/// </summary>
[GlobalClass]
public partial class MMTGearboxComponent : MMTDrivetrainNode
{
	[Export] public MMTDrivetrainNode OutputNode;
	[Export] public bool IsAutomatic = true;
	[Export] public bool AutoReverse = true;
	// Gear ratios: [Reverse, Neutral, 1st, 2nd, ...]
	[Export] public float[] GearRatios = { -4.73f, 0.0f, 4.73f, 2.73f, 1.71f, 1.13f, 0.81f };
	[Export] public float FinalDriveRatio = 5.7f;
	[Export] public float EngineIdleRpm = 500.0f;
	[Export] public float EngineMaxRpm = 2100.0f;
	
	[ExportCategory("Vehicle Type Features")]
	[Export] public bool EnableHeavyLoadLogic = true;
	[Export] public bool UseFluidCoupling = false;
	[Export] public bool InhibitUpshiftWhileSteering = true;
	[Export] public float SteerInhibitThreshold = 0.15f;
	
	[ExportCategory("Auto Shifting")]
	[Export] public float ShiftUpRpm = 1850.0f;
	[Export] public float ShiftDownRpm = 800.0f;
	[Export] public float KickdownUpRpm = 2050.0f;
	[Export] public float KickdownDownRpm = 1000.0f;
	[Export] public float ShiftDuration = 0.6f;
	[Export] public float ExpectedRpmMargin = 50.0f;

	// Default gear is 1, which corresponds to Neutral (0.0f ratio).
	public int CurrentGearIndex { get; private set; } = 1; 
	public float ClutchEngagement { get; private set; } = 0.0f;

	private int _targetGearIndex = 1;
	private float _shiftTimer = 0.0f;
	private float _lastDirectionalIntent = 0.0f;
	private float _lastActualThrottle = 0.0f; 
	private float _lastSteerIntent = 0.0f;
	private float _currentMechanicalRpm = 0.0f;

	public void ShiftUp() { if (CurrentGearIndex < GearRatios.Length - 1 && _shiftTimer <= 0) ShiftTo(CurrentGearIndex + 1); }
	public void ShiftDown() { if (CurrentGearIndex > 0 && _shiftTimer <= 0) ShiftTo(CurrentGearIndex - 1); }
	private void ShiftTo(int target) { if (target != CurrentGearIndex) { _targetGearIndex = target; _shiftTimer = ShiftDuration; } }

	public void UpdateShiftLogic(float engineRpm, float directionalIntent, float actualThrottle, float forwardSpeed, float dt, float steerIntent = 0.0f)
	{
		// Cache inputs for use in other methods like GetFeedbackRpm.
		_lastDirectionalIntent = directionalIntent;
		_lastActualThrottle = actualThrottle;
		_lastSteerIntent = steerIntent;
		
		// Kickdown and clutch engagement intent are based on the actual throttle input.
		float combinedIntent = actualThrottle; 

		// 1. Handle shift transition physics.
		if (_shiftTimer > 0.0f)
		{
			_shiftTimer -= dt;
			float progress = ShiftDuration > 0.001f ? (1.0f - _shiftTimer / ShiftDuration) : 1.0f;
			
			if (EnableHeavyLoadLogic)
			{
				// Heavy vehicles use power-shifting: the clutch is never fully disengaged
				// to prevent losing momentum and rolling backward on inclines.
				ClutchEngagement = 1.0f;
				
				// The gear ratio change happens very quickly to simulate a planetary or heavy-duty gearbox.
				if (progress > 0.2f && CurrentGearIndex != _targetGearIndex) 
					CurrentGearIndex = _targetGearIndex;
			}
			else
			{
				// Standard consumer vehicle clutch logic.
				if (progress < 0.5f) 
					ClutchEngagement = Mathf.Lerp(1.0f, 0.0f, progress * 2.0f);
				else
				{
					if (CurrentGearIndex != _targetGearIndex) CurrentGearIndex = _targetGearIndex;
					ClutchEngagement = Mathf.Lerp(0.0f, 1.0f, Mathf.Pow((progress - 0.5f) * 2.0f, 2.0f));
				}
			}
			return; 
		}

		_targetGearIndex = CurrentGearIndex;

		// 2. Clutch engagement state machine.
		if (CurrentGearIndex == 1) // Neutral
		{
			// In Neutral, the clutch must be fully disengaged to allow the engine to rev freely.
			ClutchEngagement = 0.0f; 
		}
		else if ((CurrentGearIndex == 0 || CurrentGearIndex == 2) && Mathf.Abs(forwardSpeed) < 4.0f) // From stop
		{
			if (EnableHeavyLoadLogic)
			{
				float targetClutch = 0.0f;
				if (combinedIntent > 0.05f)
				{
					// Lower the engagement point for a more aggressive clutch bite.
					float engageStartRpm = EngineIdleRpm + 200.0f; 
					float engageFullRpm = EngineMaxRpm * 0.60f;    
					targetClutch = Mathf.Clamp((engineRpm - engageStartRpm) / (engageFullRpm - engageStartRpm), 0.0f, 1.0f);
					
					// Force-apply more clutch pressure when starting on a steep incline
					// to prevent rollback and assist with takeoff.
					targetClutch = Mathf.Max(targetClutch, combinedIntent * 0.85f);
				}
				// Increase clutch actuation speed to simulate a more aggressive launch.
				float clutchSpeed = combinedIntent > 0.5f ? 4.0f : 2.0f; 
				ClutchEngagement = Mathf.MoveToward(ClutchEngagement, targetClutch, clutchSpeed * dt);
			}
			else
			{
				float engageRpm = EngineIdleRpm + 300.0f;
				float fullRpm = EngineIdleRpm + 900.0f;
				ClutchEngagement = Mathf.Clamp((engineRpm - engageRpm) / (fullRpm - engageRpm), 0.0f, 1.0f);
			}
		}
		else
		{
			// At higher gears/speeds, the clutch is fully locked.
			ClutchEngagement = 1.0f;
		}

		// 3. Automatic gear selection logic (from a stop).
		if (IsAutomatic)
		{
			// Shifting into Drive/Reverse is based on directional intent, not throttle depth.
			bool pressingForward = directionalIntent > 0.1f;
			bool pressingBackward = directionalIntent < -0.1f;

			if (Mathf.Abs(forwardSpeed) < 1.0f)
			{
				if (pressingForward && CurrentGearIndex <= 1) { ShiftTo(2); return; }
				if (pressingBackward && CurrentGearIndex >= 1 && AutoReverse) { ShiftTo(0); return; }
			}
		}

		// 4. Automatic up/down shifting logic.
		if (IsAutomatic && CurrentGearIndex >= 2 && _shiftTimer <= 0.0f)
		{
			// Inhibit upshifting while turning to maintain power through the corner.
			if (InhibitUpshiftWhileSteering && combinedIntent > SteerInhibitThreshold && steerIntent > SteerInhibitThreshold)
				return;

			float upRpm = combinedIntent > 0.8f ? KickdownUpRpm : ShiftUpRpm;
			float dnRpm = combinedIntent > 0.8f ? KickdownDownRpm : ShiftDownRpm;

			// Use the actual mechanical RPM (calculated from track/wheel speed) for shift decisions.
			// This prevents premature upshifts caused by anti-stall logic artificially inflating engine RPM.
			float sensingRpm = EnableHeavyLoadLogic ? _currentMechanicalRpm : engineRpm;

			if (sensingRpm > upRpm && combinedIntent > 0.1f && CurrentGearIndex < GearRatios.Length - 1)
			{
				float currentRatio = Mathf.Abs(GearRatios[CurrentGearIndex]);
				float nextRatio = Mathf.Abs(GearRatios[CurrentGearIndex + 1]);
				if (currentRatio > 0.01f)
				{
					float expectedRpm = sensingRpm * (nextRatio / currentRatio);
					if (expectedRpm > dnRpm + ExpectedRpmMargin) ShiftUp();
				}
			}
			// Downshifting also uses mechanical RPM. If the vehicle is slowed on an incline or rolls backward,
			// it will downshift decisively to regain torque.
			else if (sensingRpm < dnRpm && CurrentGearIndex > 2)
			{
				ShiftDown();
			}
		}
	}

	public float GetCurrentRatio()
	{
		int idx = _shiftTimer > 0.0f ? _targetGearIndex : CurrentGearIndex;
		if (idx >= 0 && idx < GearRatios.Length) return GearRatios[idx] * FinalDriveRatio;
		return 0.0f;
	}

	public override float GetFeedbackRpm(float upstreamRpm, float dt)
	{
		float outRpm = OutputNode != null ? OutputNode.GetFeedbackRpm(upstreamRpm, dt) : 0.0f;
		float ratio = GetCurrentRatio();
		float mechanicalRpm = outRpm * ratio;

		// Cache the true mechanical RPM for the automatic transmission logic.
		_currentMechanicalRpm = mechanicalRpm; 

		float combinedIntent = _lastActualThrottle;
		float freeTarget = EngineIdleRpm + (EngineMaxRpm - EngineIdleRpm) * combinedIntent;
		float freeRpm = Mathf.MoveToward(upstreamRpm, freeTarget, (EngineMaxRpm * 3.0f) * dt);

		float targetRpm = Mathf.Lerp(freeRpm, mechanicalRpm, ClutchEngagement);

		// "Power Band Defense": A virtual driver model for heavy vehicles.
		if (EnableHeavyLoadLogic && combinedIntent > 0.05f)
		{
			// When throttle is applied, aggressively maintain RPM within the optimal torque band.
			// This prevents the engine from stalling under heavy load or when rolling back.
			float powerBandRpm = EngineIdleRpm + (EngineMaxRpm - EngineIdleRpm) * 0.65f; 
			if (targetRpm < powerBandRpm)
			{
				// Simulates the driver revving the engine and slipping the clutch to keep RPM in the peak power zone.
				targetRpm = Mathf.Lerp(targetRpm, powerBandRpm, combinedIntent);
			}
		}

		return targetRpm;
	}

	public override void PushDriveTorque(float inTorque, float inInertia, float dt)
	{
		float ratio = GetCurrentRatio();
		float effClutch = ClutchEngagement;
		
		if (UseFluidCoupling)
		{
			effClutch = ClutchEngagement + (1.0f - ClutchEngagement) * 1.8f;
		}
		else if (EnableHeavyLoadLogic)
		{
			// Enhance torque transmission for heavy loads/climbing.
			// Base torque is transmitted on an exponential curve for a smoother, stronger bite.
			effClutch = Mathf.Pow(ClutchEngagement, 0.15f); 
			
			// If throttle intent is high, further boost torque transmission to simulate an aggressive clutch slip/launch.
			if (Mathf.Abs(_lastActualThrottle) > 0.5f) 
			{
				effClutch = Mathf.Max(effClutch, ClutchEngagement * 1.5f);
			}
			effClutch = Mathf.Clamp(effClutch, 0.0f, 1.0f);
		}
		
		float outTorque = inTorque * ratio * effClutch;
		float outInertia = inInertia * (ratio * ratio) * ClutchEngagement;
		
		OutputNode?.PushDriveTorque(outTorque, outInertia, dt);
	}

	public Godot.Collections.Dictionary GetDebugInfo()
	{
		return new Godot.Collections.Dictionary {
			{"is_automatic", IsAutomatic},
			{"shift_timer", _shiftTimer},
			{"current_gear_index", CurrentGearIndex},
			{"clutch_engagement", ClutchEngagement}
		};
	}
}
