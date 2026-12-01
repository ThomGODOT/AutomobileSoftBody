#include "vehicle_spawn_manager.h"

#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/collision_object3d.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/geometry_instance3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/math.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>

using namespace godot;

void VehicleSpawnManager::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_max_extra_vehicles", "value"), &VehicleSpawnManager::set_max_extra_vehicles);
	ClassDB::bind_method(D_METHOD("get_max_extra_vehicles"), &VehicleSpawnManager::get_max_extra_vehicles);
	ClassDB::bind_method(D_METHOD("set_spawn_parent_path", "value"), &VehicleSpawnManager::set_spawn_parent_path);
	ClassDB::bind_method(D_METHOD("get_spawn_parent_path"), &VehicleSpawnManager::get_spawn_parent_path);
	ClassDB::bind_method(D_METHOD("set_ground_mask", "value"), &VehicleSpawnManager::set_ground_mask);
	ClassDB::bind_method(D_METHOD("get_ground_mask"), &VehicleSpawnManager::get_ground_mask);
	ClassDB::bind_method(D_METHOD("set_spawn_lift", "value"), &VehicleSpawnManager::set_spawn_lift);
	ClassDB::bind_method(D_METHOD("get_spawn_lift"), &VehicleSpawnManager::get_spawn_lift);
	ClassDB::bind_method(D_METHOD("set_max_ray_distance", "value"), &VehicleSpawnManager::set_max_ray_distance);
	ClassDB::bind_method(D_METHOD("get_max_ray_distance"), &VehicleSpawnManager::get_max_ray_distance);
	ClassDB::bind_method(D_METHOD("set_extra_group", "value"), &VehicleSpawnManager::set_extra_group);
	ClassDB::bind_method(D_METHOD("get_extra_group"), &VehicleSpawnManager::get_extra_group);
	ClassDB::bind_method(D_METHOD("set_player_group", "value"), &VehicleSpawnManager::set_player_group);
	ClassDB::bind_method(D_METHOD("get_player_group"), &VehicleSpawnManager::get_player_group);
	ClassDB::bind_method(D_METHOD("set_control_properties", "value"), &VehicleSpawnManager::set_control_properties);
	ClassDB::bind_method(D_METHOD("get_control_properties"), &VehicleSpawnManager::get_control_properties);
	ClassDB::bind_method(D_METHOD("set_control_methods", "value"), &VehicleSpawnManager::set_control_methods);
	ClassDB::bind_method(D_METHOD("get_control_methods"), &VehicleSpawnManager::get_control_methods);
	ClassDB::bind_method(D_METHOD("set_valid_color", "value"), &VehicleSpawnManager::set_valid_color);
	ClassDB::bind_method(D_METHOD("get_valid_color"), &VehicleSpawnManager::get_valid_color);
	ClassDB::bind_method(D_METHOD("set_invalid_color", "value"), &VehicleSpawnManager::set_invalid_color);
	ClassDB::bind_method(D_METHOD("get_invalid_color"), &VehicleSpawnManager::get_invalid_color);

	ClassDB::bind_method(D_METHOD("can_spawn"), &VehicleSpawnManager::can_spawn);
	ClassDB::bind_method(D_METHOD("get_extra_count"), &VehicleSpawnManager::get_extra_count);
	ClassDB::bind_method(D_METHOD("get_extra_vehicles"), &VehicleSpawnManager::get_extra_vehicles);
	ClassDB::bind_method(D_METHOD("begin_preview", "scene", "xf"), &VehicleSpawnManager::begin_preview);
	ClassDB::bind_method(D_METHOD("has_preview"), &VehicleSpawnManager::has_preview);
	ClassDB::bind_method(D_METHOD("get_preview"), &VehicleSpawnManager::get_preview);
	ClassDB::bind_method(D_METHOD("move_preview_to_ray", "from", "dir"), &VehicleSpawnManager::move_preview_to_ray);
	ClassDB::bind_method(D_METHOD("set_preview_position", "pos"), &VehicleSpawnManager::set_preview_position);
	ClassDB::bind_method(D_METHOD("set_preview_yaw", "radians"), &VehicleSpawnManager::set_preview_yaw);
	ClassDB::bind_method(D_METHOD("rotate_preview", "radians"), &VehicleSpawnManager::rotate_preview);
	ClassDB::bind_method(D_METHOD("get_preview_yaw"), &VehicleSpawnManager::get_preview_yaw);
	ClassDB::bind_method(D_METHOD("is_preview_valid"), &VehicleSpawnManager::is_preview_valid);
	ClassDB::bind_method(D_METHOD("commit_preview", "force"), &VehicleSpawnManager::commit_preview, DEFVAL(false));
	ClassDB::bind_method(D_METHOD("cancel_preview"), &VehicleSpawnManager::cancel_preview);
	ClassDB::bind_method(D_METHOD("despawn", "car"), &VehicleSpawnManager::despawn);
	ClassDB::bind_method(D_METHOD("despawn_all"), &VehicleSpawnManager::despawn_all);
	ClassDB::bind_method(D_METHOD("set_player_control", "car", "enabled"), &VehicleSpawnManager::set_player_control);
	ClassDB::bind_method(D_METHOD("swap_player", "new_player", "old_player"), &VehicleSpawnManager::swap_player);

	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_extra_vehicles", PROPERTY_HINT_RANGE, "0,3,1"), "set_max_extra_vehicles", "get_max_extra_vehicles");
	ADD_PROPERTY(PropertyInfo(Variant::NODE_PATH, "spawn_parent_path"), "set_spawn_parent_path", "get_spawn_parent_path");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "ground_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_ground_mask", "get_ground_mask");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "spawn_lift", PROPERTY_HINT_RANGE, "0,2,0.05"), "set_spawn_lift", "get_spawn_lift");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_ray_distance", PROPERTY_HINT_RANGE, "5,1000,1"), "set_max_ray_distance", "get_max_ray_distance");
	ADD_PROPERTY(PropertyInfo(Variant::STRING_NAME, "extra_group"), "set_extra_group", "get_extra_group");
	ADD_PROPERTY(PropertyInfo(Variant::STRING_NAME, "player_group"), "set_player_group", "get_player_group");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "control_properties"), "set_control_properties", "get_control_properties");
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "control_methods"), "set_control_methods", "get_control_methods");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "valid_color"), "set_valid_color", "get_valid_color");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "invalid_color"), "set_invalid_color", "get_invalid_color");

	ADD_SIGNAL(MethodInfo("vehicle_spawned", PropertyInfo(Variant::OBJECT, "vehicle", PROPERTY_HINT_NODE_TYPE, "Node3D"), PropertyInfo(Variant::INT, "id")));
	ADD_SIGNAL(MethodInfo("vehicle_despawned", PropertyInfo(Variant::OBJECT, "vehicle", PROPERTY_HINT_NODE_TYPE, "Node3D")));
	ADD_SIGNAL(MethodInfo("preview_validity_changed", PropertyInfo(Variant::BOOL, "valid")));
	ADD_SIGNAL(MethodInfo("spawn_rejected", PropertyInfo(Variant::STRING, "reason")));
}

VehicleSpawnManager::VehicleSpawnManager() {
	control_properties.push_back("player_controlled");
	control_properties.push_back("controllable");
	control_methods.push_back("set_player_controlled");
	control_methods.push_back("set_controllable");
}

void VehicleSpawnManager::set_max_extra_vehicles(int value) {
	max_extra = std::clamp(value, 0, HARD_LIMIT);
}

Node3D *VehicleSpawnManager::_preview() const {
	if (preview_id == 0) {
		return nullptr;
	}
	return Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(preview_id));
}

Node *VehicleSpawnManager::_host() const {
	Node *host = nullptr;
	if (!spawn_parent_path.is_empty()) {
		host = const_cast<VehicleSpawnManager *>(this)->get_node_or_null(spawn_parent_path);
	}
	if (host == nullptr && is_inside_tree()) {
		host = get_tree()->get_current_scene();
	}
	return host;
}

void VehicleSpawnManager::_prune() {
	for (size_t i = 0; i < extras.size();) {
		Node *node = Object::cast_to<Node>(UtilityFunctions::instance_from_id(extras[i]));
		if (node == nullptr || node->is_queued_for_deletion()) {
			extras.erase(extras.begin() + i);
		} else {
			i++;
		}
	}
}

void VehicleSpawnManager::_remove_extra(uint64_t id) {
	extras.erase(std::remove(extras.begin(), extras.end(), id), extras.end());
}

void VehicleSpawnManager::_freeze(Node3D *car, bool frozen) {
	RigidBody3D *body = Object::cast_to<RigidBody3D>(car);
	if (body == nullptr) {
		return;
	}
	if (frozen) {
		body->set_freeze_mode(RigidBody3D::FREEZE_MODE_KINEMATIC);
		body->set_freeze_enabled(true);
	} else {
		body->set_freeze_enabled(false);
		body->set_linear_velocity(Vector3());
		body->set_angular_velocity(Vector3());
		body->set_sleeping(false);
	}
}

void VehicleSpawnManager::_style_preview(Node3D *car) {
	saved_overlays.clear();
	saved_collisions.clear();
	preview_material.instantiate();
	preview_material->set_shading_mode(BaseMaterial3D::SHADING_MODE_UNSHADED);
	preview_material->set_transparency(BaseMaterial3D::TRANSPARENCY_ALPHA);
	preview_material->set_albedo(invalid_color);

	Array visuals = car->find_children("*", "GeometryInstance3D", true, false);
	for (int i = 0; i < visuals.size(); i++) {
		Object *obj = visuals[i];
		GeometryInstance3D *geo = Object::cast_to<GeometryInstance3D>(obj);
		if (geo == nullptr) {
			continue;
		}
		saved_overlays.push_back({ geo->get_instance_id(), geo->get_material_overlay() });
		geo->set_material_overlay(preview_material);
	}

	std::vector<CollisionObject3D *> bodies;
	if (CollisionObject3D *root = Object::cast_to<CollisionObject3D>(car)) {
		bodies.push_back(root);
	}
	Array found = car->find_children("*", "CollisionObject3D", true, false);
	for (int i = 0; i < found.size(); i++) {
		Object *obj = found[i];
		if (CollisionObject3D *co = Object::cast_to<CollisionObject3D>(obj)) {
			bodies.push_back(co);
		}
	}
	for (CollisionObject3D *co : bodies) {
		saved_collisions.push_back({ co->get_instance_id(), co->get_collision_layer(), co->get_collision_mask() });
		co->set_collision_layer(0);
		co->set_collision_mask(0);
	}
}

void VehicleSpawnManager::_restore_preview(Node3D *car) {
	for (const SavedOverlay &saved : saved_overlays) {
		GeometryInstance3D *geo = Object::cast_to<GeometryInstance3D>(UtilityFunctions::instance_from_id(saved.id));
		if (geo != nullptr) {
			geo->set_material_overlay(saved.overlay);
		}
	}
	for (const SavedCollision &saved : saved_collisions) {
		CollisionObject3D *co = Object::cast_to<CollisionObject3D>(UtilityFunctions::instance_from_id(saved.id));
		if (co != nullptr) {
			co->set_collision_layer(saved.layer);
			co->set_collision_mask(saved.mask);
		}
	}
	saved_overlays.clear();
	saved_collisions.clear();
	preview_material.unref();
}

void VehicleSpawnManager::_measure(Node3D *car) {
	Transform3D inverse = car->get_global_transform().affine_inverse();
	bool first = true;
	AABB box;
	Array visuals = car->find_children("*", "GeometryInstance3D", true, false);
	for (int i = 0; i < visuals.size(); i++) {
		Object *obj = visuals[i];
		GeometryInstance3D *geo = Object::cast_to<GeometryInstance3D>(obj);
		if (geo == nullptr || !geo->is_visible_in_tree()) {
			continue;
		}
		AABB local = (inverse * geo->get_global_transform()).xform(geo->get_aabb());
		if (local.size.length_squared() < 0.0001f) {
			continue;
		}
		if (first) {
			box = local;
			first = false;
		} else {
			box = box.merge(local);
		}
	}
	if (first) {
		box = AABB(Vector3(-1.0f, 0.0f, -2.2f), Vector3(2.0f, 1.4f, 4.4f));
	}
	preview_aabb = box;
}

void VehicleSpawnManager::_set_valid(bool valid) {
	if (preview_material.is_valid()) {
		preview_material->set_albedo(valid ? valid_color : invalid_color);
	}
	if (valid != preview_valid) {
		preview_valid = valid;
		emit_signal("preview_validity_changed", valid);
	}
}

void VehicleSpawnManager::_refresh_validity() {
	Node3D *car = _preview();
	if (car == nullptr) {
		return;
	}
	bool ok = has_ground;
	if (ok) {
		Ref<World3D> world = car->get_world_3d();
		PhysicsDirectSpaceState3D *space = world.is_valid() ? world->get_direct_space_state() : nullptr;
		if (space != nullptr) {
			Vector3 size = preview_aabb.size;
			Ref<BoxShape3D> box;
			box.instantiate();
			box->set_size(Vector3(std::max(size.x * 0.9f, 0.2f), std::max(size.y * 0.55f, 0.2f), std::max(size.z * 0.92f, 0.2f)));
			Vector3 centre = preview_aabb.position + Vector3(size.x * 0.5f, size.y * 0.7f, size.z * 0.5f);
			Ref<PhysicsShapeQueryParameters3D> query;
			query.instantiate();
			query->set_shape(box);
			query->set_transform(car->get_global_transform() * Transform3D(Basis(), centre));
			query->set_collision_mask(0xFFFFFFFF);
			Array hits = space->intersect_shape(query, 1);
			ok = hits.is_empty();
		}
	}
	_set_valid(ok);
}

void VehicleSpawnManager::_apply_transform(const Vector3 &pos) {
	Node3D *car = _preview();
	if (car == nullptr) {
		return;
	}
	car->set_global_transform(Transform3D(Basis(Vector3(0.0f, 1.0f, 0.0f), preview_yaw), pos));
	_refresh_validity();
}

bool VehicleSpawnManager::can_spawn() {
	_prune();
	return (int)extras.size() < max_extra;
}

int VehicleSpawnManager::get_extra_count() {
	_prune();
	return (int)extras.size();
}

Array VehicleSpawnManager::get_extra_vehicles() {
	_prune();
	Array out;
	for (uint64_t id : extras) {
		out.push_back(UtilityFunctions::instance_from_id(id));
	}
	return out;
}

Node3D *VehicleSpawnManager::begin_preview(const Ref<PackedScene> &scene, const Transform3D &xf) {
	cancel_preview();
	if (scene.is_null()) {
		emit_signal("spawn_rejected", "no_scene");
		return nullptr;
	}
	if (!can_spawn()) {
		emit_signal("spawn_rejected", "limit");
		return nullptr;
	}
	Node *host = _host();
	if (host == nullptr) {
		emit_signal("spawn_rejected", "no_parent");
		return nullptr;
	}
	Node3D *car = Object::cast_to<Node3D>(scene->instantiate());
	if (car == nullptr) {
		emit_signal("spawn_rejected", "not_3d");
		return nullptr;
	}
	car->set_process_mode(Node::PROCESS_MODE_DISABLED);
	car->set_name(vformat("Sandbox_%d", next_id));
	host->add_child(car);
	if (player_group != StringName()) {
		car->remove_from_group(player_group);
	}
	preview_yaw = xf.basis.get_euler().y;
	car->set_global_transform(Transform3D(Basis(Vector3(0.0f, 1.0f, 0.0f), preview_yaw), xf.origin));
	_freeze(car, true);
	_measure(car);
	_style_preview(car);
	preview_id = car->get_instance_id();
	preview_valid = false;
	has_ground = true;
	_refresh_validity();
	return car;
}

bool VehicleSpawnManager::has_preview() const {
	return _preview() != nullptr;
}

Node3D *VehicleSpawnManager::get_preview() const {
	return _preview();
}

bool VehicleSpawnManager::move_preview_to_ray(const Vector3 &from, const Vector3 &dir) {
	Node3D *car = _preview();
	if (car == nullptr) {
		return false;
	}
	Ref<World3D> world = car->get_world_3d();
	PhysicsDirectSpaceState3D *space = world.is_valid() ? world->get_direct_space_state() : nullptr;
	if (space == nullptr) {
		return false;
	}
	Ref<PhysicsRayQueryParameters3D> ray = PhysicsRayQueryParameters3D::create(from, from + dir.normalized() * max_ray_distance, ground_mask);
	Dictionary hit = space->intersect_ray(ray);
	if (hit.is_empty()) {
		has_ground = false;
		_refresh_validity();
		return false;
	}
	has_ground = true;
	Vector3 point = hit["position"];
	point.y += spawn_lift - preview_aabb.position.y;
	_apply_transform(point);
	return true;
}

void VehicleSpawnManager::set_preview_position(const Vector3 &pos) {
	has_ground = true;
	_apply_transform(pos);
}

void VehicleSpawnManager::set_preview_yaw(float radians) {
	Node3D *car = _preview();
	if (car == nullptr) {
		return;
	}
	preview_yaw = Math::wrapf(radians, -3.14159265358979323846f, 3.14159265358979323846f);
	_apply_transform(car->get_global_position());
}

void VehicleSpawnManager::rotate_preview(float radians) {
	set_preview_yaw(preview_yaw + radians);
}

Node3D *VehicleSpawnManager::commit_preview(bool force) {
	Node3D *car = _preview();
	if (car == nullptr) {
		return nullptr;
	}
	if (!can_spawn()) {
		emit_signal("spawn_rejected", "limit");
		return nullptr;
	}
	if (!force && !preview_valid) {
		emit_signal("spawn_rejected", "blocked");
		return nullptr;
	}
	_restore_preview(car);
	car->set_process_mode(Node::PROCESS_MODE_INHERIT);
	_freeze(car, false);
	set_player_control(car, false);
	if (player_group != StringName()) {
		car->remove_from_group(player_group);
	}
	car->add_to_group(extra_group);
	int id = next_id++;
	extras.push_back(car->get_instance_id());
	preview_id = 0;
	preview_valid = false;
	emit_signal("vehicle_spawned", car, id);
	return car;
}

void VehicleSpawnManager::cancel_preview() {
	Node3D *car = _preview();
	preview_id = 0;
	preview_valid = false;
	saved_overlays.clear();
	saved_collisions.clear();
	preview_material.unref();
	if (car != nullptr) {
		car->queue_free();
	}
}

void VehicleSpawnManager::despawn(Node3D *car) {
	if (car == nullptr) {
		return;
	}
	uint64_t id = car->get_instance_id();
	if (std::find(extras.begin(), extras.end(), id) == extras.end()) {
		return;
	}
	_remove_extra(id);
	emit_signal("vehicle_despawned", car);
	car->queue_free();
}

void VehicleSpawnManager::despawn_all() {
	std::vector<uint64_t> copy = extras;
	for (uint64_t id : copy) {
		despawn(Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(id)));
	}
}

void VehicleSpawnManager::set_player_control(Node3D *car, bool enabled) {
	if (car == nullptr) {
		return;
	}
	for (int i = 0; i < control_properties.size(); i++) {
		StringName name = control_properties[i];
		if (car->get(name).get_type() == Variant::BOOL) {
			car->set(name, enabled);
		}
	}
	bool handled = false;
	for (int i = 0; i < control_methods.size(); i++) {
		StringName name = control_methods[i];
		if (car->has_method(name)) {
			car->call(name, enabled);
			handled = true;
			break;
		}
	}
	if (!handled && car->has_method("set_controls_locked")) {
		car->call("set_controls_locked", !enabled);
		if (!enabled && car->has_method("shutdown_engine")) {
			car->call("shutdown_engine");
		} else if (enabled && car->has_method("resume_engine")) {
			car->call("resume_engine");
		}
	}
}

bool VehicleSpawnManager::swap_player(Node3D *new_player, Node3D *old_player) {
	if (new_player == nullptr || old_player == nullptr || new_player == old_player) {
		return false;
	}
	uint64_t new_id = new_player->get_instance_id();
	auto it = std::find(extras.begin(), extras.end(), new_id);
	if (it == extras.end()) {
		return false;
	}
	*it = old_player->get_instance_id();
	set_player_control(old_player, false);
	set_player_control(new_player, true);
	new_player->remove_from_group(extra_group);
	old_player->add_to_group(extra_group);
	if (player_group != StringName()) {
		old_player->remove_from_group(player_group);
		new_player->add_to_group(player_group);
	}
	return true;
}

void VehicleSpawnManager::_notification(int what) {
	if (what == NOTIFICATION_EXIT_TREE) {
		cancel_preview();
	}
}
