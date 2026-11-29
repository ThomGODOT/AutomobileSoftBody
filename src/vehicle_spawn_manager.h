#pragma once

#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/classes/ref.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/node_path.hpp>
#include <godot_cpp/variant/packed_string_array.hpp>
#include <godot_cpp/variant/string_name.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <vector>

namespace godot {

class VehicleSpawnManager : public Node {
	GDCLASS(VehicleSpawnManager, Node)

public:
	static constexpr int HARD_LIMIT = 3;

private:
	struct SavedOverlay {
		uint64_t id;
		Ref<Material> overlay;
	};
	struct SavedCollision {
		uint64_t id;
		uint32_t layer;
		uint32_t mask;
	};

	int max_extra = HARD_LIMIT;
	NodePath spawn_parent_path;
	uint32_t ground_mask = 1;
	float spawn_lift = 0.2f;
	float max_ray_distance = 120.0f;
	StringName extra_group = "sandbox_car";
	StringName player_group = "player_car";
	PackedStringArray control_properties;
	PackedStringArray control_methods;
	Color valid_color = Color(0.1f, 1.0f, 0.55f, 0.38f);
	Color invalid_color = Color(1.0f, 0.2f, 0.2f, 0.42f);

	uint64_t preview_id = 0;
	bool preview_valid = false;
	float preview_yaw = 0.0f;
	AABB preview_aabb;
	bool has_ground = false;
	Ref<StandardMaterial3D> preview_material;
	std::vector<SavedOverlay> saved_overlays;
	std::vector<SavedCollision> saved_collisions;
	std::vector<uint64_t> extras;
	int next_id = 1;

	Node3D *_preview() const;
	Node *_host() const;
	void _prune();
	void _freeze(Node3D *car, bool frozen);
	void _style_preview(Node3D *car);
	void _restore_preview(Node3D *car);
	void _measure(Node3D *car);
	void _refresh_validity();
	void _apply_transform(const Vector3 &pos);
	void _set_valid(bool valid);
	void _remove_extra(uint64_t id);

protected:
	static void _bind_methods();

public:
	VehicleSpawnManager();
	void set_max_extra_vehicles(int value);
	int get_max_extra_vehicles() const { return max_extra; }
	void set_spawn_parent_path(const NodePath &value) { spawn_parent_path = value; }
	NodePath get_spawn_parent_path() const { return spawn_parent_path; }
	void set_ground_mask(uint32_t value) { ground_mask = value; }
	uint32_t get_ground_mask() const { return ground_mask; }
	void set_spawn_lift(float value) { spawn_lift = value; }
	float get_spawn_lift() const { return spawn_lift; }
	void set_max_ray_distance(float value) { max_ray_distance = value; }
	float get_max_ray_distance() const { return max_ray_distance; }
	void set_extra_group(const StringName &value) { extra_group = value; }
	StringName get_extra_group() const { return extra_group; }
	void set_player_group(const StringName &value) { player_group = value; }
	StringName get_player_group() const { return player_group; }
	void set_control_properties(const PackedStringArray &value) { control_properties = value; }
	PackedStringArray get_control_properties() const { return control_properties; }
	void set_control_methods(const PackedStringArray &value) { control_methods = value; }
	PackedStringArray get_control_methods() const { return control_methods; }
	void set_valid_color(const Color &value) { valid_color = value; }
	Color get_valid_color() const { return valid_color; }
	void set_invalid_color(const Color &value) { invalid_color = value; }
	Color get_invalid_color() const { return invalid_color; }

	bool can_spawn();
	int get_extra_count();
	Array get_extra_vehicles();

	Node3D *begin_preview(const Ref<PackedScene> &scene, const Transform3D &xf);
	bool has_preview() const;
	Node3D *get_preview() const;
	bool move_preview_to_ray(const Vector3 &from, const Vector3 &dir);
	void set_preview_position(const Vector3 &pos);
	void set_preview_yaw(float radians);
	void rotate_preview(float radians);
	float get_preview_yaw() const { return preview_yaw; }
	bool is_preview_valid() const { return preview_valid; }
	Node3D *commit_preview(bool force = false);
	void cancel_preview();

	void despawn(Node3D *car);
	void despawn_all();
	void set_player_control(Node3D *car, bool enabled);
	bool swap_player(Node3D *new_player, Node3D *old_player);

	void _notification(int what);
};

} // namespace godot
