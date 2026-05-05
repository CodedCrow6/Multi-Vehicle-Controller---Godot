# res://vehicle/mmt_tank_debug_display.gd
extends Control
class_name MMTTankDebugDisplay

# Bitmasks for debug sections.
const SECTION_VEHICLE    : int = 1 << 0 # 1
const SECTION_INPUT      : int = 1 << 1 # 2
const SECTION_ENGINE     : int = 1 << 2 # 4
const SECTION_GEARBOX    : int = 1 << 3 # 8
const SECTION_DIFFERENTIAL: int = 1 << 4 # 16
const SECTION_TRACKS     : int = 1 << 5 # 32

@export_category("Display Settings")
@export_flags("Vehicle:1", "Input:2", "Engine:4", "Gearbox:8", "Differential:16", "Tracks:32")
var display_sections: int = 63 # Default: all enabled

@export var update_interval: float = 0.05
@export var font_size: int = 16
@export var panel_margin: int = 16

@export_category("Colors")
@export var color_header: Color = Color.YELLOW
@export var color_good: Color = Color.LIME_GREEN
@export var color_warning: Color = Color.ORANGE
@export var color_bad: Color = Color.RED
@export var color_accent: Color = Color.CYAN
@export var background_color: Color = Color(0.03, 0.03, 0.08, 0.88)

#--- Runtime State ---
var _tank: MMTTankBody
var _accumulator: float = 0.0
var _rich_label: RichTextLabel
var _available_mask: int = 0
var _effective_mask: int = 0


func _ready() -> void:
	_tank = get_parent() as MMTTankBody
	if not _tank:
		push_error("MMTTankDebugDisplay must be a child of an MMTTankBody node.")
		queue_free()
		return
	
	_create_ui()
	set_anchors_and_offsets_preset(Control.PRESET_TOP_LEFT)
	position = Vector2(panel_margin, panel_margin)
	_detect_available_sections()


func _detect_available_sections() -> void:
	_available_mask = 0
	_available_mask |= SECTION_VEHICLE
	_available_mask |= SECTION_INPUT
	if _tank.engine:     _available_mask |= SECTION_ENGINE
	if _tank.gearbox:    _available_mask |= SECTION_GEARBOX
	if _tank.track_diff: _available_mask |= SECTION_DIFFERENTIAL
	if _tank.left_track or _tank.right_track:
		_available_mask |= SECTION_TRACKS


# Programmatically create the UI to avoid scene dependencies.
func _create_ui() -> void:
	var panel := PanelContainer.new()
	var margin := MarginContainer.new()
	_rich_label = RichTextLabel.new()

	add_child(panel)
	panel.add_child(margin)
	margin.add_child(_rich_label)

	var style := StyleBoxFlat.new()
	style.bg_color = background_color
	style.set_corner_radius_all(8)
	panel.add_theme_stylebox_override("panel", style)

	_rich_label.bbcode_enabled = true
	_rich_label.fit_content = true
	_rich_label.autowrap_mode = TextServer.AUTOWRAP_OFF
	_rich_label.add_theme_font_size_override("normal_font_size", font_size)
	_rich_label.add_theme_constant_override("line_separation", 6)

	margin.add_theme_constant_override("margin_left", 14)
	margin.add_theme_constant_override("margin_top", 12)
	margin.add_theme_constant_override("margin_right", 18)
	margin.add_theme_constant_override("margin_bottom", 12)


func _process(delta: float) -> void:
	if not _tank: return
	
	_accumulator += delta
	if _accumulator >= update_interval:
		_accumulator = 0.0
		_update_debug_text()


# Core update loop to generate and display the debug text.
func _update_debug_text() -> void:
	_effective_mask = display_sections & _available_mask
	var lines: PackedStringArray = []

	#--- VEHICLE ---
	if _effective_mask & SECTION_VEHICLE:
		var speed_kmh: float = _tank.linear_velocity.length() * 3.6
		var forward_speed: float = -_tank.transform.basis.z.dot(_tank.linear_velocity)
		lines.append("[color=%s]=== VEHICLE ===[/color]" % _h(color_header))
		lines.append("Speed: [color=%s]%.1f km/h[/color]  %s" % [
			_h(color_good), speed_kmh, _format_direction(forward_speed)
		])
		lines.append("")

	#--- INPUT ---
	if _effective_mask & SECTION_INPUT:
		lines.append("[color=%s]=== INPUT ===[/color]" % _h(color_header))
		
		# NOTE: Data is fetched via the public get_debug_info() method to respect encapsulation.
		var tank_info = _tank.get_debug_info()
		var throttle_in = tank_info.get("throttle_input", 0.0)
		var brake_in = tank_info.get("brake_input", 0.0)
		var steer_in = tank_info.get("steer_input", 0.0)
		
		var thr_str: String = "[color=%s]%+.2f[/color]" % [_h_cond(throttle_in > 0.01, color_good, "gray"), throttle_in]
		var brk_str: String = "[color=%s]%.2f[/color]" % [_h_cond(brake_in > 0.01, color_bad, "gray"), brake_in]
		lines.append("Thr: %s  |  Steer(intent): %s  |  Brk: %s" % [
			thr_str, _format_steer_intent(steer_in), brk_str
		])
		lines.append("")

	#--- ENGINE ---
	if _effective_mask & SECTION_ENGINE:
		var ei = _tank.engine.get_debug_info()
		lines.append("[color=%s]=== ENGINE ===[/color]" % _h(color_header))
		lines.append("RPM: %s  |  Torque: %.0f Nm" % [_format_rpm(ei.rpm, ei.max_rpm), ei.output_torque])
		lines.append("Throttle(eng): [color=%s]%.2f[/color]" % [_h(color_good), ei.throttle])
		lines.append("")

	#--- GEARBOX ---
	if _effective_mask & SECTION_GEARBOX:
		var gb = _tank.gearbox
		var mode_str = "AUTO" if gb.is_automatic else "MANUAL"
		var shift_str = "[color=%s][SHIFTING][/color]" % _h(color_warning) if gb.shift_timer > 0.0 else ""
		lines.append("[color=%s]=== GEARBOX ===[/color]" % _h(color_header))
		lines.append("Mode: %s  |  Gear: [color=white]%s[/color]  |  Clutch: %.2f%s" % [
				mode_str, _format_gear(gb.current_gear_index), gb.clutch_engagement, shift_str
		])
		if gb.use_fluid_coupling:
			lines.append("TC Multiplier: [color=%s]%.2fx[/color]" % [_h(color_accent), gb._current_tc_multiplier])
		lines.append("")

	#--- DIFFERENTIAL ---
	if _effective_mask & SECTION_DIFFERENTIAL:
		var di = _tank.track_diff.get_debug_info()
		lines.append("[color=%s]=== DIFFERENTIAL ===[/color]" % _h(color_header))
		lines.append("Steer(phys): [color=%s]%+.2f[/color]  |  Mode: %s" % [
			_h_cond(abs(di.steer_input) > 0.05, color_accent, "gray"), di.steer_input, _format_diff_mode(di.mode)
		])
		lines.append("")

	#--- TRACKS ---
	if _effective_mask & SECTION_TRACKS:
		lines.append("[color=%s]=== TRACKS ===[/color]" % _h(color_header))
		var track_refs = [_tank.left_track, _tank.right_track]
		var track_labels = [
			"[color=%s]LEFT :[/color]" % _h(color_warning),
			"[color=%s]RIGHT:[/color]" % _h(color_good)
		]
		for i in range(2):
			if not track_refs[i]: continue
			var track = track_refs[i]
			var info: Dictionary = track.GetDebugInfo()
			
			# 将 info 字典传给格式化函数，彻底切断对底层节点的依赖
			var grip_str = _format_grip(info) 
			var sb_str = "[color=%s]%.0f Nm[/color]" %[_h_cond(info.get("steer_brake_pending", 0.0) > 10.0, color_bad, "gray"), info.get("steer_brake_pending", 0.0)]
			
			lines.append("%s RPM: %5.0f | Vel: %+5.2f m/s | Grip: %s" % [
				track_labels[i], info.get("rpm", 0.0), info.get("surface_vel", 0.0), grip_str
			])
			lines.append("       Drive: %6.0f Nm | Load: %6.0f Nm | SteerBrk: %s" %[
				info.get("drive_torque", 0.0), info.get("load_torque", 0.0), sb_str
			])

	_rich_label.text = "\n".join(lines)


#--- Formatting Helpers ---

# NOTE: The helper functions `_h` and `_h_cond` were named this way to avoid
# a name collision bug in a previous version of GDScript.
# _h: Gets the HTML hex code for a color.
# _h_cond: Gets the HTML hex code for one of two colors based on a condition.
func _h(color: Color) -> String:
	return color.to_html(false)

func _h_cond(cond: bool, color_true: Color, color_false) -> String:
	var c = color_true if cond else (color_false if color_false is Color else Color(color_false))
	return c.to_html(false)

func _format_direction(forward_speed: float) -> String:
	return "[color=%s]▶ FWD[/color]" % _h(color_good) if forward_speed >= 0.0 else \
		   "[color=%s]◀ REV[/color]" % _h(color_warning)

func _format_steer_intent(steer: float) -> String:
	var c = _h_cond(abs(steer) > 0.05, color_accent, "gray")
	if steer > 0.05: return "[color=%s]◄ L %+.2f[/color]" % [c, steer]
	if steer < -0.05: return "[color=%s]%+.2f R ►[/color]" % [c, steer]
	return "[color=%s]%+.2f[/color]" % [c, steer]

func _format_rpm(rpm: float, max_rpm: float) -> String:
	var pct = clamp(rpm / max(max_rpm, 1.0), 0.0, 1.0)
	var c = color_good
	if pct > 0.9: c = color_bad
	elif pct > 0.7: c = color_warning
	return "[color=%s]%.0f / %.0f[/color]" % [_h(c), rpm, max_rpm]

func _format_gear(index: int) -> String:
	var names = ["R", "N", "1", "2", "3", "4", "5", "6", "7", "8"]
	return names[index] if index >= 0 and index < names.size() else "?"

func _format_diff_mode(mode: String) -> String:
	var c_str = "gray"
	if mode == "left_turn" or mode == "right_turn": c_str = _h(color_accent)
	elif mode == "straight": c_str = _h(color_good)
	return "[color=%s]%s[/color]" % [c_str, mode.to_upper()]

# 之前的写法依赖访问 _road_wheels，现在改为从纯数据读取
func _format_grip(track_info: Dictionary) -> String:
	# 安全地获取 C# 层传递过来的数据
	var grounded_wheels: int = track_info.get("grounded_wheels", 0)
	var total_wheels: int = track_info.get("total_wheels", 0)
	
	if total_wheels == 0: return "[color=gray]-/-[/color]"
	
	var c = color_bad
	if grounded_wheels == total_wheels: c = color_good
	elif grounded_wheels > 0: c = color_warning
	
	return "[color=%s]%d/%d[/color]" % [_h(c), grounded_wheels, total_wheels]
