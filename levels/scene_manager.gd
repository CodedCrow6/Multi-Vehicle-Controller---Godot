extends Node
const MAIN_MENU_PATH = "res://levels/main_menu.tscn"

func go_to_menu():
	get_tree().change_scene_to_file(MAIN_MENU_PATH)
