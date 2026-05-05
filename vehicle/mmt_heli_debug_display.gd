# res://vehicle/mmt_heli_debug_display.gd
extends Control
class_name MMTHeliDebugDisplay

#region Constants
# --- Bitmasks for UI Sections ---
const SEC_VEHICLE     : int = 1 << 0
const SEC_INPUT       : int = 1 << 1
const SEC_ENGINE      : int = 1 << 2
const SEC_ROTORS      : int = 1 << 3
const SEC_MIXER       : int = 1 << 4
const SEC_SAS         : int = 1 << 5 # Stability Augmentation System / Aerodynamics
const SEC_EQUILIBRIUM : int = 1 << 6 # Force/Torque balance analysis
const SEC_COM         : int = 1 << 7 # Center of Mass
const SEC_VALIDATION  : int = 1 << 8 # Physics model health checks

# --- Bitmasks for 3D Visualizers ---
const VIZ_LIFT        : int = 1 << 0
const VIZ_TORQUE      : int = 1 << 1
const VIZ_DISC        : int = 1 << 2
const VIZ_ANGVEL      : int = 1 << 3
const VIZ_LINVEL      : int = 1 << 4
const VIZ_COM         : int = 1 << 5
const VIZ_BODY_FRAME  : int = 1 << 6
const VIZ_AERO_FORCES : int = 1 << 7
const VIZ_RADAR       : int = 1 << 8

# --- Physics Validation Thresholds ---
const THRESH_COM_OFFSET_M    : float = 0.015   # Max allowed horizontal offset between CoM and main rotor hub
const THRESH_YAW_TORQUE_NM   : float = 50.0    # Max allowed yaw torque imbalance for hover validation
const THRESH_PITCH_TORQUE_NM : float = 100.0
const THRESH_ROLL_TORQUE_NM  : float = 100.0
const THRESH_VERT_FORCE_N    : float = 0.05    # Max allowed vertical force imbalance (as a percentage of weight) for hover
const THRESH_POWER_WARN_PCT  : float = 85.0    # Power usage percentage at which warnings appear
const THRESH_TQ_MATCH_PCT    : float = 5.0     # Max allowed mismatch percentage between engine output and rotor load
const VNE_MS                 : float = 78.3    # Never Exceed Speed in m/s
const RATED_POWER_W          : float = 313000.0 # Allison 250-C20B engine power rating
#endregion


#region Exported Properties
@export_group("2D Panel")
@export_flags(
	"Vehicle:1","Input:2","Engine:4","Rotors:8",
	"Mixer:16","SAS:32","Equilibrium:64","CoM:128","Validation:256"
)
var panel_sections : int = 511
@export var data_update_interval : float = 0.08
@export var font_size            : int   = 13
@export var panel_offset         : Vector2 = Vector2(10.0, 10.0)
@export var column_width         : int = 270

@export_group("3D Visualization")
@export_flags(
	"Lift:1","Torque:2","RotorDisc:4","AngularVel:8",
	"LinearVel:16","CenterOfMass:32","BodyFrame:64","AeroForces:128",
	"Radar:256"
)
var viz_sections : int = 511
@export var lift_arrow_scale   : float = 0.00008
@export var torque_arrow_scale : float = 0.0015
@export var vel_arrow_scale    : float = 0.35
@export var angvel_arrow_scale : float = 3.5
@export var frame_axis_len     : float = 3.0
@export var disc_segments      : int   = 32

@export_group("Colors")
@export var col_good    : Color = Color(0.4,  1.0,  0.4)
@export var col_warning : Color = Color(1.0,  0.6,  0.1)
@export var col_bad     : Color = Color(1.0,  0.25, 0.25)
@export var col_accent  : Color = Color(0.3,  0.9,  1.0)
@export var col_neutral : Color = Color(0.75, 0.75, 0.75)
@export var col_bg      : Color = Color(0.03, 0.03, 0.08, 0.92)
@export var col3d_main_disc : Color = Color(0.0,  0.9,  1.0,  0.8)
@export var col3d_tail_disc : Color = Color(1.0,  0.85, 0.0,  0.8)
@export var col3d_lift      : Color = Color(0.0,  1.0,  0.5,  1.0)
@export var col3d_torque    : Color = Color(1.0,  0.4,  0.0,  1.0)
@export var col3d_angvel    : Color = Color(0.75, 0.2,  1.0,  1.0)
@export var col3d_linvel    : Color = Color(0.2,  0.5,  1.0,  1.0)
@export var col3d_com       : Color = Color(1.0,  0.2,  0.2,  1.0)
@export var col3d_x_axis    : Color = Color(1.0,  0.2,  0.2,  0.9)
@export var col3d_y_axis    : Color = Color(0.2,  1.0,  0.2,  0.9)
@export var col3d_z_axis    : Color = Color(0.2,  0.4,  1.0,  0.9)
@export var col3d_aero_drag : Color = Color(0.8,  0.5,  0.0,  1.0)
@export var col3d_sas_damp  : Color = Color(0.6,  0.0,  0.8,  1.0)
@export var col3d_radar_hit : Color = Color("#17611766")
@export var col3d_radar_miss: Color = Color("#53535326")
#endregion


#region Internal State
var _heli  : MMTHeliBody
var _acc   : float = 0.0 # Accumulator for the 2D update interval
var _avail : int   = 0   # Bitmask of available sections based on component detection

var _label_left  : RichTextLabel
var _label_mid   : RichTextLabel
var _label_right : RichTextLabel

# Cache the text for each column to avoid unnecessary RichTextLabel updates.
var _text_left  : String = ""
var _text_mid   : String = ""
var _text_right : String = ""
#endregion


#region Initialization
func _ready() -> void:
	_heli = get_parent() as MMTHeliBody
	if not _heli:
		push_error("MMTHeliDebugDisplay must be a direct child of an MMTHeliBody node.")
		queue_free()
		return
	set_anchors_and_offsets_preset(Control.PRESET_TOP_LEFT)
	position = panel_offset
	_detect_available_sections()
	_build_ui()

func _detect_available_sections() -> void:
	# Some sections are always considered available.
	_avail = SEC_VEHICLE | SEC_INPUT | SEC_COM | SEC_VALIDATION | SEC_EQUILIBRIUM | SEC_SAS
	# Other sections depend on whether the corresponding component node exists.
	if _heli.turboshaft:                     _avail |= SEC_ENGINE
	if _heli.main_rotor or _heli.tail_rotor: _avail |= SEC_ROTORS
	if _heli.input_mixer:                    _avail |= SEC_MIXER

func _build_ui() -> void:
	var hbox := HBoxContainer.new()
	hbox.add_theme_constant_override("separation", 6)
	add_child(hbox)
	_label_left  = _make_column(hbox)
	_label_mid   = _make_column(hbox)
	_label_right = _make_column(hbox)

func _make_column(parent: Control) -> RichTextLabel:
	var panel := PanelContainer.new()
	var style := StyleBoxFlat.new()
	style.bg_color = col_bg
	style.set_corner_radius_all(4)
	panel.add_theme_stylebox_override("panel", style)
	panel.custom_minimum_size.x = column_width
	panel.size_flags_horizontal = Control.SIZE_SHRINK_BEGIN

	var margin := MarginContainer.new()
	for s in ["left", "top", "right", "bottom"]:
		margin.add_theme_constant_override("margin_" + s, 6)
	panel.add_child(margin)

	var label := RichTextLabel.new()
	label.bbcode_enabled   = true
	label.fit_content      = true
	label.autowrap_mode    = TextServer.AUTOWRAP_OFF
	label.scroll_active    = false
	label.custom_minimum_size.x = column_width - 12
	label.add_theme_font_size_override("normal_font_size", font_size)
	label.add_theme_constant_override("line_separation", 2)
	margin.add_child(label)

	parent.add_child(panel)
	return label
#endregion


#region Main Loop
func _process(delta: float) -> void:
	if not _heli: return

	# 3D drawing should happen every frame for smoothness.
	_draw_3d()

	# 2D text updates are throttled to save performance.
	_acc += delta
	if _acc < data_update_interval: return
	_acc = 0.0

	var effective_mask := panel_sections & _avail
	_rebuild_columns(effective_mask)

func _rebuild_columns(eff: int) -> void:
	# --- Left Column: Flight & Engine ---
	var L := PackedStringArray()
	if eff & SEC_VEHICLE: _sec_vehicle(L)
	if eff & SEC_INPUT:   _sec_input(L)
	if eff & SEC_ENGINE:  _sec_engine(L)
	var new_left := "\n".join(L)
	if new_left != _text_left:
		_text_left = new_left
		_label_left.text = _text_left

	# --- Middle Column: Systems ---
	var M := PackedStringArray()
	if eff & SEC_ROTORS: _sec_rotors(M)
	if eff & SEC_MIXER:  _sec_mixer(M)
	if eff & SEC_SAS:    _sec_sas(M)
	var new_mid := "\n".join(M)
	if new_mid != _text_mid:
		_text_mid = new_mid
		_label_mid.text = _text_mid

	# --- Right Column: Physics & Analysis ---
	var R := PackedStringArray()
	if eff & SEC_COM:         _sec_com(R)
	if eff & SEC_EQUILIBRIUM: _sec_equilibrium(R)
	if eff & SEC_VALIDATION:  _sec_validation(R)
	var new_right := "\n".join(R)
	if new_right != _text_right:
		_text_right = new_right
		_label_right.text = _text_right
#endregion


#region 2D Panel Sections
# --- Left Column Sections ---
func _sec_vehicle(bb: PackedStringArray) -> void:
	var lv      := _heli.linear_velocity
	var spd     := lv.length() * 3.6
	var alt     := _heli.global_position.y
	var vs      := lv.y
	var basis   := _heli.global_transform.basis
	var euler   := basis.get_euler()
	var pitch_d := rad_to_deg(euler.x)
	var roll_d  := rad_to_deg(euler.z)
	var hdg_d   := fmod(rad_to_deg(euler.y) + 360.0, 360.0)
	var local_vel := basis.inverse() * lv
	var up_dot    := basis.y.dot(Vector3.UP)

	bb.append("[color=%s]FLIGHT STATE[/color]" % _h(col_accent))
	bb.append("SPD  %s" % _cv(spd,     "%.0f km/h", true))
	bb.append("ALT  %s" % _cv(alt,     "%.1f m",    alt > 0.5))
	bb.append("VS   %s" % _cv(vs,      "%+.1f m/s", absf(vs) < 3.0))
	bb.append("PIT  %s" % _cv(pitch_d, "%+.1f°",    absf(pitch_d) < 15.0))
	bb.append("ROL  %s" % _cv(roll_d,  "%+.1f°",    absf(roll_d)  < 15.0))
	bb.append("HDG  [color=%s]%.0f°[/color]" % [_h(col_neutral), hdg_d])
	bb.append("Vx   [color=%s]%+.1f m/s[/color]" % [_h(col_neutral), local_vel.x])
	bb.append("Vz   [color=%s]%+.1f m/s[/color]" % [_h(col_neutral), -local_vel.z])
	bb.append("UP·DOT %s" % _cv(up_dot, "%.3f", up_dot > 0.85)) # Body tilt relative to world up
	bb.append("")

func _sec_input(bb: PackedStringArray) -> void:
	var inp := _heli._active_input
	bb.append("[color=%s]INPUTS[/color]" % _h(col_accent))
	bb.append("ENG  [color=%s]%s[/color]" % [
		_h(col_good if inp.engine_run else col_warning),
		"RUN" if inp.engine_run else "OFF"
	])
	bb.append("COL  %s" % _fc(inp.collective_intent,   false))
	bb.append("CYP  %s" % _fc(inp.cyclic_pitch_intent, true))
	bb.append("CYR  %s" % _fc(inp.cyclic_roll_intent,  true))
	bb.append("YAW  %s" % _fc(inp.yaw_pedal_intent,    true))
	bb.append("")

func _sec_engine(bb: PackedStringArray) -> void:
	if not _heli.turboshaft: return
	var e       := _heli.turboshaft.get_debug_info()
	var rpm     : float = e.get("rpm",        0.0)
	var target  : float = e.get("target_rpm", 0.0)
	var gov     : float = e.get("governor",   0.0)
	var tq      : float = e.get("torque",     0.0)
	var ok      : bool  = rpm > target * 0.85
	var shaft_pw : float = 0.0
	if _heli.main_rotor and _heli.transmission:
		shaft_pw = absf(tq * (rpm / 60.0 * TAU))
	var pw_pct   : float = shaft_pw / maxf(RATED_POWER_W, 1.0) * 100.0

	bb.append("[color=%s]TURBOSHAFT[/color]" % _h(col_accent))
	bb.append("RPM  %s / [color=%s]%.0f[/color]" % [_cv(rpm, "%.0f", ok), _h(col_neutral), target])
	bb.append("GOV  %s" % _fc(gov, false))
	bb.append("TQ   [color=%s]%.0f Nm[/color]" % [_h(col_neutral), tq])
	bb.append("PWR  [color=%s]%.1f kW (%.0f%%)[/color]" % [
		_h(col_good if pw_pct < THRESH_POWER_WARN_PCT else col_warning),
		shaft_pw * 0.001, pw_pct
	])
	bb.append("")

# --- Middle Column Sections ---
func _sec_rotors(bb: PackedStringArray) -> void:
	bb.append("[color=%s]ROTORS[/color]" % _h(col_accent))

	if _heli.main_rotor:
		var d    := _heli.main_rotor.get_debug_info()
		var rpm  : float = d.get("rpm",          0.0)
		var col  : float = d.get("collective",   0.0)
		var lift : float = d.get("lift_n",       0.0)
		var drv  : float = d.get("drive_torque", 0.0)
		var drg  : float = d.get("drag_torque",  0.0)
		bb.append("[color=%s]MAIN[/color]" % _h(col_accent))
		bb.append(" RPM   %s"              % _cv(rpm,  "%.0f",    rpm  > 400.0))
		bb.append(" COL   %s"              % _fc(col,  false))
		bb.append(" LIFT  [color=%s]%.0f N[/color]"  % [_h(col_good),    lift])
		bb.append(" DRV   [color=%s]%.0f Nm[/color]" % [_h(col_neutral), drv])
		bb.append(" DRG   [color=%s]%.0f Nm[/color]" % [_h(col_warning), drg])

	if _heli.tail_rotor:
		var d    := _heli.tail_rotor.get_debug_info()
		var rpm  : float = d.get("rpm",          0.0)
		var col  : float = d.get("collective",   0.0)
		var lift : float = d.get("lift_n",       0.0)
		var drv  : float = d.get("drive_torque", 0.0)
		var drg  : float = d.get("drag_torque",  0.0)
		bb.append("[color=%s]TAIL[/color]" % _h(col_accent))
		bb.append(" RPM   %s"              % _cv(rpm,  "%.0f",    rpm  > 1800.0))
		bb.append(" COL   %s"              % _fc(col,  false))
		bb.append(" LIFT  [color=%s]%.0f N[/color]"  % [_h(col_good),    lift])
		bb.append(" DRV   [color=%s]%.0f Nm[/color]" % [_h(col_neutral), drv])
		bb.append(" DRG   [color=%s]%.0f Nm[/color]" % [_h(col_warning), drg])
	bb.append("")

func _sec_mixer(bb: PackedStringArray) -> void:
	if not _heli.input_mixer: return
	var m = _heli.input_mixer.get_debug_info()

	var target_alt = m.get("dbg_target_alt", 0.0)
	var alt_status = m.get("dbg_alt_status", "")
	var hover_status = m.get("dbg_hover_status", "")
	var tt_roll_ff = m.get("dbg_tt_roll_ff", 0.0)
	var radar_alt = m.get("dbg_radar_alt", -1.0)

	var cur_alt = _heli.global_position.y
	var local_vel = _heli.global_transform.basis.inverse() * _heli.linear_velocity

	bb.append("[color=%s]ALTITUDE FBW[/color]" % _h(col_accent))
	bb.append("Target Alt  [color=%s]%.1f m[/color]" %[_h(col_neutral), target_alt])
	bb.append("Current Alt [color=%s]%.1f m[/color]" % [_h(col_neutral), cur_alt])

	var radar_ok = radar_alt >= 0.0 and radar_alt < (_heli.input_mixer.radar_ray_length - 1.0)
	var radar_col = col_good if radar_ok else col_warning
	bb.append("Radar Alt   [color=%s]%.1f m (%s)[/color]" % [_h(radar_col), radar_alt, "LOCK" if radar_ok else "N/A"])

	var alt_col = col_warning
	if "Done" in alt_status or "Locked" in alt_status: alt_col = col_good
	elif "Assist" in alt_status: alt_col = col_accent
	elif "Impact Threat" in alt_status and _heli.input_mixer._dbg_impact_threat > 0.95: alt_col = col_bad

	bb.append("Status      [color=%s]%s[/color]" % [_h(alt_col), alt_status])
	bb.append("")

	bb.append("[color=%s]DRIFT FBW[/color]" % _h(col_accent))

	var hov_col = col_good if "Perfect Hover" in hover_status else (col_accent if "Player" in hover_status else col_warning)
	bb.append("Mode        [color=%s]%s[/color]" % [_h(hov_col), hover_status])

	var drift_x = local_vel.x
	var drift_z = -local_vel.z

	var _vel_str = func(val: float, pos_word: String, neg_word: String) -> String:
		if absf(val) < 0.2: return "[color=%s]● Stable[/color]" % _h(col_good)
		elif val > 0: return "[color=%s]>> %s %.1f m/s[/color]" %[_h(col_warning), pos_word, absf(val)]
		else: return "[color=%s]<< %s %.1f m/s[/color]" %[_h(col_warning), neg_word, absf(val)]

	bb.append("Lateral      %s" % _vel_str.call(drift_x, "Right", "Left"))
	bb.append("Longitudinal %s" % _vel_str.call(drift_z, "Fwd", "Aft"))
	bb.append("")

	bb.append("[color=%s]TRANSLATING TENDENCY COMP.[/color]" % _h(col_accent))
	var roll_deg = rad_to_deg(tt_roll_ff)
	if absf(roll_deg) > 0.1:
		bb.append("Status     [color=%s]ACTIVE[/color]" % _h(col_good))
		bb.append("Auto Roll  [color=%s]Applying %.1f° left roll[/color]" % [_h(col_neutral), absf(roll_deg)])
		bb.append("           [color=%s](to counter tail rotor thrust)[/color]" % _h(Color(0.6, 0.6, 0.6)))
	else:
		bb.append("Status     [color=%s]INACTIVE[/color]" % _h(col_neutral))
	bb.append("")

func _sec_sas(bb: PackedStringArray) -> void:
	var pr    := _heli._dbg_pr_damp.length()
	var yaw   := _heli._dbg_yaw_damp.length()
	var drag  := _heli._dbg_drag_force.length()
	var basis := _heli.global_transform.basis
	var up_dot : float = basis.y.dot(Vector3.UP)

	bb.append("[color=%s]AERO / DAMPING[/color]" % _h(col_accent))
	bb.append("P/R DAMP  [color=%s]%.0f Nm[/color]" % [_h(col_neutral), pr])
	bb.append("YAW DAMP  [color=%s]%.0f Nm[/color]" % [_h(col_neutral), yaw])
	bb.append("DRAG      [color=%s]%.0f N[/color]"  % [_h(col_neutral), drag])
	bb.append("UP·DOT    %s"                         % _cv(up_dot, "%.3f", up_dot > 0.85))

	if _heli.main_rotor and absf(_heli.main_rotor.spin_vel) > 1.0:
		var av          := _heli.angular_velocity
		var spin_axis   := basis.y * (_heli.main_rotor.spin_vel * _heli.gyro_effect_scale)
		var gyro_tq_mag := (spin_axis.cross(av) * _heli.main_rotor.rotor_inertia * 0.5).length()
		bb.append("GYRO TQ   [color=%s]%.0f Nm[/color]" % [_h(col_neutral), gyro_tq_mag])
	bb.append("")

# --- Right Column Sections ---
func _sec_com(bb: PackedStringArray) -> void:
	var com    := _heli.center_of_mass
	var com_w  := _heli.global_transform * com
	var custom : bool = _heli.center_of_mass_mode == RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM

	bb.append("[color=%s]CENTER OF MASS[/color]" % _h(col_accent))
	bb.append("MODE   [color=%s]%s[/color]" % [
		_h(col_good if custom else col_warning),
		"CUSTOM" if custom else "AUTO"
	])
	bb.append("LCL X  [color=%s]%+.3f[/color]" % [_h(col_neutral), com.x])
	bb.append("LCL Y  [color=%s]%+.3f[/color]" % [_h(col_neutral), com.y])
	bb.append("LCL Z  [color=%s]%+.3f[/color]" % [_h(col_neutral), com.z])
	bb.append("WLD Y  [color=%s]%.2f m[/color]" % [_h(col_neutral), com_w.y])
	var gc_ok : bool = com_w.y > 0.3
	bb.append("GND CLR  %s" % _cv(com_w.y, "%.2f m", gc_ok))

	if _heli.main_rotor:
		var mrl := _heli.to_local(_heli.main_rotor.global_position)
		var ox  := mrl.x - com.x
		var oy  := mrl.y - com.y
		var oz  := mrl.z - com.z
		var xok : bool = absf(ox) < THRESH_COM_OFFSET_M
		var zok : bool = absf(oz) < THRESH_COM_OFFSET_M
		bb.append("MR OFS X  %s" % _cv(ox, "%+.4f", xok))
		bb.append("MR OFS Y  [color=%s]%+.3f[/color]" % [_h(col_neutral), oy])
		bb.append("MR OFS Z  %s" % _cv(oz, "%+.4f", zok))
		bb.append("ALIGN     [color=%s]%s[/color]" % [
			_h(col_good if xok and zok else col_bad),
			"OK" if xok and zok else "OFFSET"
		])

	if _heli.tail_rotor:
		var trl   := _heli.to_local(_heli.tail_rotor.global_position)
		var arm_z := absf(trl.z - com.z)
		var arm_x := absf(trl.x - com.x)
		var arm_y := absf(trl.y - com.y)
		bb.append("TR ARM Z  [color=%s]%.3f m[/color]" % [_h(col_neutral), arm_z])
		bb.append("TR ARM X  [color=%s]%.3f m[/color]" % [_h(col_neutral), arm_x])
		bb.append("TR ARM Y  [color=%s]%.3f m[/color]" % [_h(col_neutral), arm_y])
	bb.append("")

func _sec_equilibrium(bb: PackedStringArray) -> void:
	if not _heli.main_rotor: return
	var mr    := _heli.main_rotor
	var com   := _heli.center_of_mass
	var lift  := mr.lift_force_world.length()
	var mass  := _heli.mass
	var g     := float(ProjectSettings.get_setting("physics/3d/default_gravity"))
	var wt    := mass * g
	var yaw_rate := _heli.angular_velocity.y
	var vert_err := lift - wt

	var yaw_err := 0.0
	var mr_tq := mr.aero_drag_torque_magnitude
	if _heli.tail_rotor:
		var trl = _heli.to_local(_heli.tail_rotor.global_position)
		var arm = maxf(absf(trl.z - com.z), 0.1)
		var tr_tq = _heli.tail_rotor.lift_force_world.length() * arm
		yaw_err = tr_tq - mr_tq

	var _bal = func(val: float, thresh: float, unit: String) -> String:
		if absf(val) <= thresh: return "[color=%s]● Balanced[/color]" % _h(col_good)
		elif val > thresh: return "[color=%s]>>> Off by %+.0f %s[/color]" % [_h(col_warning), val, unit]
		else: return "[color=%s]<<< Off by %+.0f %s[/color]" %[_h(col_warning), val, unit]

	bb.append("[color=%s]EQUILIBRIUM[/color]" % _h(col_accent))

	var is_stable = absf(vert_err) < 200.0 and absf(yaw_err) < 50.0 and _heli.linear_velocity.length() < 1.0
	bb.append("Overall    %s" % ("[color=%s][ STABLE HOVER ][/color]" % _h(col_good) if is_stable else "[color=%s][ MANEUVERING ][/color]" % _h(col_warning)))
	bb.append("")

	bb.append("Lift/Weight [color=%s]%.0f / %.0f N[/color]" % [_h(col_neutral), lift, wt])
	bb.append("Vertical    %s" % _bal.call(vert_err, wt * 0.02, "N"))
	bb.append("")

	bb.append("MR Torque   [color=%s]%.0f Nm[/color]" % [_h(col_warning), mr_tq])
	bb.append("Yaw Balance %s" % _bal.call(yaw_err, 40.0, "Nm"))
	bb.append("Yaw Rate    %s" % ("[color=%s]● Stable[/color]" % _h(col_good) if absf(yaw_rate) < 0.05 else "[color=%s]%.2f r/s[/color]" %[_h(col_warning), yaw_rate]))
	bb.append("")

func _sec_validation(bb: PackedStringArray) -> void:
	if not _heli.main_rotor:
		bb.append("[color=%s]VALIDATION[/color]" % _h(col_accent))
		bb.append("[color=%s]NO MAIN ROTOR[/color]" % _h(col_bad))
		return

	var mr     := _heli.main_rotor
	var tail_r := _heli.tail_rotor
	var com    := _heli.center_of_mass
	var mass   := _heli.mass
	var g      : float = float(ProjectSettings.get_setting("physics/3d/default_gravity"))
	var wt     := mass * g

	var mrl      := _heli.to_local(mr.global_position)
	var com_x_ok : bool = absf(mrl.x - com.x) < THRESH_COM_OFFSET_M
	var com_z_ok : bool = absf(mrl.z - com.z) < THRESH_COM_OFFSET_M
	var com_ok   : bool = com_x_ok and com_z_ok

	var lift    := mr.lift_force_world.length()
	var twr     : float = lift / maxf(wt, 1.0)
	var twr_ok  : bool  = twr >= 0.95 and twr <= 1.15

	var vert_err := lift - wt
	var hover_ok : bool = absf(vert_err) < wt * THRESH_VERT_FORCE_N

	var yaw_ok  : bool  = false
	var yaw_err : float = 0.0
	if tail_r:
		var trl  := _heli.to_local(tail_r.global_position)
		var arm  := maxf(absf(trl.z - com.z), 0.1)
		var mtq  := mr.aero_drag_torque_magnitude
		var ttq  := tail_r.lift_force_world.length() * arm
		yaw_err   = ttq - mtq
		yaw_ok    = absf(yaw_err) < THRESH_YAW_TORQUE_NM

	var disk_area     : float = PI * mr.rotor_radius * mr.rotor_radius
	var air_density   : float = 1.225
	var vi            : float = 0.0
	if disk_area > 0.1 and lift > 10.0: vi = sqrt(lift / (2.0 * air_density * disk_area))
	var induced_pw  : float = lift * vi
	var profile_pw  : float = mr.aero_drag_torque_magnitude * absf(mr.spin_vel)
	var parasite_pw : float = _heli._dbg_drag_force.length() * _heli.linear_velocity.length()
	var total_pw    : float = induced_pw + profile_pw + parasite_pw
	var power_pct   : float = total_pw / maxf(RATED_POWER_W, 1.0) * 100.0
	var power_ok    : bool  = power_pct < THRESH_POWER_WARN_PCT
	var margin_kw   : float = (RATED_POWER_W - total_pw) * 0.001

	var tq_ok    : bool  = true
	var tq_err_pct : float = 0.0
	if _heli.turboshaft and _heli.transmission:
		var e_info     := _heli.turboshaft.get_debug_info()
		var eng_tq     : float = e_info.get("torque", 0.0)
		var mr_gear    : float = _heli.transmission.main_gear_ratio
		var tr_gear    : float = _heli.transmission.tail_gear_ratio
		var mr_load_eq : float = mr.aero_drag_torque_magnitude / maxf(mr_gear, 1.0)
		var tr_load_eq : float = (tail_r.aero_drag_torque_magnitude if tail_r else 0.0) / maxf(tr_gear, 1.0)
		var total_load : float = mr_load_eq + tr_load_eq
		var current_rpm = e_info.get("rpm", 0.0)
		var target_rpm = e_info.get("target_rpm", 0.0)
		var is_rpm_stable = absf(current_rpm - target_rpm) < target_rpm * 0.02
		if total_load < 5.0 or not is_rpm_stable: tq_err_pct = 0.0
		else: tq_err_pct = absf(eng_tq - total_load) / maxf(total_load, 1.0) * 100.0
		tq_ok = tq_err_pct < THRESH_TQ_MATCH_PCT

	var tip_spd : float = absf(mr.spin_vel) * mr.rotor_radius
	var fwd_spd : float = maxf(_heli.linear_velocity.dot(-_heli.global_transform.basis.z), 0.0)
	var mu      : float = fwd_spd / maxf(tip_spd, 1.0)
	var rbs_ok  : bool  = mu < 0.28

	bb.append("[color=%s]VALIDATION[/color]" % _h(col_accent))
	bb.append("CoM ALIGN  %s" % _st(com_ok))
	bb.append("TWR        %s  [color=%s]%.3f[/color]" % [_st(twr_ok), _h(col_good if twr_ok else col_warning), twr])
	bb.append("           [color=%s]%.0f / %.0f N[/color]" % [_h(col_neutral), lift, wt])
	bb.append("HOVER      %s  [color=%s]%+.0f N[/color]" % [_st(hover_ok), _h(col_good if hover_ok else col_bad), vert_err])
	bb.append("YAW BAL    %s  [color=%s]%+.0f Nm[/color]" % [_st(yaw_ok), _h(col_good if yaw_ok else col_bad), yaw_err])
	bb.append("TQ MATCH   %s  [color=%s]%.1f%%[/color]" % [_st(tq_ok), _h(col_good if tq_ok else col_bad), tq_err_pct])
	bb.append("INDUCED    [color=%s]%.1f kW[/color]"  % [_h(col_neutral), induced_pw  * 0.001])
	bb.append("PROFILE    [color=%s]%.1f kW[/color]"  % [_h(col_neutral), profile_pw  * 0.001])
	bb.append("PARASITE   [color=%s]%.1f kW[/color]"  % [_h(col_neutral), parasite_pw * 0.001])
	bb.append("TOTAL PWR  %s  [color=%s]%.1f kW (%.0f%%)[/color]" % [_st(power_ok), _h(col_good if power_ok else col_warning), total_pw * 0.001, power_pct])
	bb.append("MARGIN     [color=%s]%+.1f kW[/color]" % [_h(col_good if margin_kw > 30.0 else col_warning), margin_kw])
	bb.append("RBS μ      %s  [color=%s]%.3f[/color]" % [_st(rbs_ok), _h(col_good if rbs_ok else col_warning), mu])
	bb.append("")
#endregion


#region 3D Visualization
func _draw_3d() -> void:
	if not Engine.has_singleton("DebugDraw3D"): return
	if viz_sections & VIZ_LIFT:        _viz_lift()
	if viz_sections & VIZ_TORQUE:      _viz_torque()
	if viz_sections & VIZ_DISC:        _viz_disc()
	if viz_sections & VIZ_ANGVEL:      _viz_angvel()
	if viz_sections & VIZ_LINVEL:      _viz_linvel()
	if viz_sections & VIZ_COM:         _viz_com()
	if viz_sections & VIZ_BODY_FRAME:  _viz_frame()
	if viz_sections & VIZ_AERO_FORCES: _viz_aero()
	if viz_sections & VIZ_RADAR:       _viz_radar()

func _viz_lift() -> void:
	var rotors : Array[MMTRotorComponent] = []
	if _heli.main_rotor: rotors.append(_heli.main_rotor)
	if _heli.tail_rotor: rotors.append(_heli.tail_rotor)
	for rotor in rotors:
		var f   : Vector3 = rotor.lift_force_world
		if f.length_squared() < 1.0: continue
		var sc  : float = lift_arrow_scale if rotor == _heli.main_rotor else lift_arrow_scale * 5.0
		var tip : float = 0.20             if rotor == _heli.main_rotor else 0.12
		DebugDraw3D.draw_arrow(rotor.global_position, rotor.global_position + f * sc, col3d_lift, tip)

func _viz_torque() -> void:
	if not _heli.main_rotor: return
	var mr     := _heli.main_rotor
	var basis  := _heli.global_transform.basis
	var hub    := mr.global_position + basis.y * 0.3
	var tq_mag := mr.aero_drag_torque_magnitude
	if tq_mag < 10.0: return
	var r  := mr.rotor_radius * 0.8
	var lp := hub - basis.x * r
	var rp := hub + basis.x * r
	var fd := basis.z * (-mr.spin_direction)
	var al := tq_mag * torque_arrow_scale * 0.5
	DebugDraw3D.draw_arrow(rp, rp + fd * al, col3d_torque, 0.2)
	DebugDraw3D.draw_arrow(lp, lp - fd * al, col3d_torque, 0.2)
	DebugDraw3D.draw_line(lp, rp, Color(col3d_torque, 0.5))

func _viz_disc() -> void:
	if _heli.main_rotor: _draw_disc(_heli.main_rotor, col3d_main_disc, disc_segments)
	if _heli.tail_rotor: _draw_disc(_heli.tail_rotor, col3d_tail_disc, maxi(12, disc_segments / 2))

func _draw_disc(rotor: MMTRotorComponent, base_col: Color, segs: int) -> void:
	var hub    := rotor.global_position
	var radius := rotor.rotor_radius
	var bb     := _heli.global_transform.basis
	var dn     : Vector3
	if rotor.rotor_type == MMTRotorComponent.RotorType.MAIN:
		dn = (bb.y + (-bb.z) * rotor._actual_tilt_x + bb.x * rotor._actual_tilt_z).normalized()
	else:
		dn = bb.x * rotor.spin_direction
	
	var ref  := Vector3.UP if absf(dn.dot(Vector3.UP)) < 0.95 else Vector3.RIGHT
	var dx   := dn.cross(ref).normalized()
	var dz   := dn.cross(dx).normalized()
	var br   : float = 0.25 + rotor.current_collective * 0.75
	var col  := Color(base_col.r * br, base_col.g * br, base_col.b * br, base_col.a)
	var step := TAU / float(segs)
	var prev : Vector3
	for i in range(segs + 1):
		var a  := float(i) * step
		var pt := hub + (dx * cos(a) + dz * sin(a)) * radius
		if i > 0: DebugDraw3D.draw_line(prev, pt, col)
		prev = pt
	
	if absf(dn.dot(Vector3.UP)) < 0.9995:
		var arrow_end := hub + dn * (radius * 0.4)
		DebugDraw3D.draw_arrow(hub, arrow_end, col, 0.12)

func _viz_frame() -> void:
	var org   := _heli.global_position
	var basis := _heli.global_transform.basis
	DebugDraw3D.draw_arrow(org, org + basis.x * frame_axis_len, col3d_x_axis, 0.12)
	DebugDraw3D.draw_arrow(org, org + basis.y * frame_axis_len, col3d_y_axis, 0.12)
	DebugDraw3D.draw_arrow(org, org - basis.z * frame_axis_len, col3d_z_axis, 0.12)

func _viz_aero() -> void:
	var org  := _heli.global_position
	var drag := _heli._dbg_drag_force
	if drag.length_squared() > 0.5:
		DebugDraw3D.draw_arrow(org, org + drag * 0.01, col3d_aero_drag, 0.15)
	var prd := _heli._dbg_pr_damp
	if prd.length_squared() > 1.0:
		DebugDraw3D.draw_arrow(org, org + prd.normalized() * minf(prd.length() * 0.005, 2.5), col3d_sas_damp, 0.12)

func _viz_radar() -> void:
	if not _heli.input_mixer: return
	var m = _heli.input_mixer.get_debug_info()
	var start_pt := m.get("dbg_radar_start", Vector3.ZERO) as Vector3
	var end_pt   := m.get("dbg_radar_end", Vector3.ZERO) as Vector3
	var is_hit   := m.get("dbg_radar_hit", false) as bool
	if start_pt.is_equal_approx(end_pt): return
	var col = col3d_radar_hit if is_hit else col3d_radar_miss
	DebugDraw3D.draw_line(start_pt, end_pt, col)
	if is_hit:
		DebugDraw3D.draw_sphere(end_pt, 0.08, col)

func _viz_angvel() -> void:
	var av := _heli.angular_velocity
	if av.length_squared() < 0.005: return
	var base := _heli.global_position + Vector3.UP * 1.5
	DebugDraw3D.draw_arrow(base, base + av * angvel_arrow_scale, col3d_angvel, 0.14)

func _viz_linvel() -> void:
	var lv := _heli.linear_velocity
	if lv.length_squared() < 0.04: return
	var org := _heli.global_position
	DebugDraw3D.draw_arrow(org, org + lv * vel_arrow_scale, col3d_linvel, 0.14)
	if _heli.input_mixer:
		var inf := _heli.input_mixer.get_debug_info()
		if inf.get("sas_active", false):
			var hv := Vector3(lv.x, 0.0, lv.z)
			if hv.length() > 0.5:
				DebugDraw3D.draw_line(org, org - hv * vel_arrow_scale, Color.MAGENTA)

func _viz_com() -> void:
	var cl    := _heli.center_of_mass
	var cw    := _heli.global_transform * cl
	var org   := _heli.global_position
	var basis := _heli.global_transform.basis
	DebugDraw3D.draw_sphere(cw, 0.25, col3d_com)
	DebugDraw3D.draw_line(org, cw, col3d_com)
	DebugDraw3D.draw_arrow(cw, cw + basis.x * 0.6, Color(1, 0.3, 0.3, 0.7), 0.08)
	DebugDraw3D.draw_arrow(cw, cw + basis.y * 0.6, Color(0.3, 1, 0.3, 0.7), 0.08)
	DebugDraw3D.draw_arrow(cw, cw - basis.z * 0.6, Color(0.3, 0.5, 1, 0.7), 0.08)
	if _heli.main_rotor:
		var mp  := _heli.main_rotor.global_position
		var cp  := Vector3(cw.x, mp.y, cw.z)
		var mrp := Vector3(mp.x, mp.y, mp.z)
		DebugDraw3D.draw_line(mp, mrp, Color(1, 1, 0, 0.5))
		DebugDraw3D.draw_line(cw, cp,  Color(1, 0, 0, 0.5))
		if mrp.distance_to(cp) > 0.01:
			DebugDraw3D.draw_line(cp, mrp, Color(1, 0.5, 0, 0.8))
#endregion


#region Helper Utilities
# Returns the hex code for a color, for use in BBCode.
func _h(c: Color) -> String:
	return c.to_html(false)

# Formats a value with color based on a boolean condition.
func _cv(value: float, fmt: String, is_good: bool) -> String:
	return "[color=%s]%s[/color]" % [_h(col_good if is_good else col_warning), fmt % value]

# Returns a colored status symbol (check or cross).
func _st(ok: bool) -> String:
	return "[color=%s]%s[/color]" % [_h(col_good if ok else col_bad), "✓" if ok else "✗"]

# Formats a float value, coloring it based on whether it's near zero.
func _fc(value: float, bipolar: bool) -> String:
	var centered : bool = absf(value) < 0.05
	var c := col_neutral if centered else col_accent
	return "[color=%s]%s[/color]" % [_h(c), ("%+.2f" if bipolar else "%.2f") % value]
#endregion
