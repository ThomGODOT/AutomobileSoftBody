#include "crash_replay_recorder.h"

#include <godot_cpp/classes/camera_attributes.hpp>
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/environment.hpp>
#include <godot_cpp/classes/rigid_body3d.hpp>
#include <godot_cpp/classes/scene_tree.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/core/class_db.hpp>
#include <godot_cpp/core/memory.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <algorithm>
#include <cmath>

using namespace godot;

namespace {
const int SHOT_COUNT = 6;
const int SHOT_SEQUENCE[SHOT_COUNT] = { 0, 1, 3, 2, 4, 5 };
const float SHOT_FOV[SHOT_COUNT] = { 65.0f, 40.0f, 55.0f, 50.0f, 55.0f, 50.0f };
const char *SHOT_NAMES[SHOT_COUNT] = { "CHASE", "SIDE", "FRONT", "IMPACT", "ORBIT", "DRONE" };
const Vector3 UP = Vector3(0.0f, 1.0f, 0.0f);

float smooth01(float x) {
	x = std::clamp(x, 0.0f, 1.0f);
	return x * x * (3.0f - 2.0f * x);
}
} // namespace

void CrashReplayRecorder::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_record_hz", "value"), &CrashReplayRecorder::set_record_hz);
	ClassDB::bind_method(D_METHOD("get_record_hz"), &CrashReplayRecorder::get_record_hz);
	ClassDB::bind_method(D_METHOD("set_pre_seconds", "value"), &CrashReplayRecorder::set_pre_seconds);
	ClassDB::bind_method(D_METHOD("get_pre_seconds"), &CrashReplayRecorder::get_pre_seconds);
	ClassDB::bind_method(D_METHOD("set_post_seconds", "value"), &CrashReplayRecorder::set_post_seconds);
	ClassDB::bind_method(D_METHOD("get_post_seconds"), &CrashReplayRecorder::get_post_seconds);
	ClassDB::bind_method(D_METHOD("set_crash_decel", "value"), &CrashReplayRecorder::set_crash_decel);
	ClassDB::bind_method(D_METHOD("get_crash_decel"), &CrashReplayRecorder::get_crash_decel);
	ClassDB::bind_method(D_METHOD("set_min_speed", "value"), &CrashReplayRecorder::set_min_speed);
	ClassDB::bind_method(D_METHOD("get_min_speed"), &CrashReplayRecorder::get_min_speed);
	ClassDB::bind_method(D_METHOD("set_clip_gap", "value"), &CrashReplayRecorder::set_clip_gap);
	ClassDB::bind_method(D_METHOD("get_clip_gap"), &CrashReplayRecorder::get_clip_gap);
	ClassDB::bind_method(D_METHOD("set_max_clips", "value"), &CrashReplayRecorder::set_max_clips);
	ClassDB::bind_method(D_METHOD("get_max_clips"), &CrashReplayRecorder::get_max_clips);
	ClassDB::bind_method(D_METHOD("set_auto_record", "value"), &CrashReplayRecorder::set_auto_record);
	ClassDB::bind_method(D_METHOD("get_auto_record"), &CrashReplayRecorder::get_auto_record);
	ClassDB::bind_method(D_METHOD("set_replay_speed", "value"), &CrashReplayRecorder::set_replay_speed);
	ClassDB::bind_method(D_METHOD("get_replay_speed"), &CrashReplayRecorder::get_replay_speed);
	ClassDB::bind_method(D_METHOD("set_cut_seconds", "value"), &CrashReplayRecorder::set_cut_seconds);
	ClassDB::bind_method(D_METHOD("get_cut_seconds"), &CrashReplayRecorder::get_cut_seconds);
	ClassDB::bind_method(D_METHOD("set_slowmo_scale", "value"), &CrashReplayRecorder::set_slowmo_scale);
	ClassDB::bind_method(D_METHOD("get_slowmo_scale"), &CrashReplayRecorder::get_slowmo_scale);
	ClassDB::bind_method(D_METHOD("set_slowmo_window", "value"), &CrashReplayRecorder::set_slowmo_window);
	ClassDB::bind_method(D_METHOD("get_slowmo_window"), &CrashReplayRecorder::get_slowmo_window);
	ClassDB::bind_method(D_METHOD("set_shake_strength", "value"), &CrashReplayRecorder::set_shake_strength);
	ClassDB::bind_method(D_METHOD("get_shake_strength"), &CrashReplayRecorder::get_shake_strength);
	ClassDB::bind_method(D_METHOD("set_loop_playback", "value"), &CrashReplayRecorder::set_loop_playback);
	ClassDB::bind_method(D_METHOD("get_loop_playback"), &CrashReplayRecorder::get_loop_playback);

	ClassDB::bind_method(D_METHOD("register_vehicle", "vehicle"), &CrashReplayRecorder::register_vehicle);
	ClassDB::bind_method(D_METHOD("unregister_vehicle", "vehicle"), &CrashReplayRecorder::unregister_vehicle);
	ClassDB::bind_method(D_METHOD("clear_tracks"), &CrashReplayRecorder::clear_tracks);
	ClassDB::bind_method(D_METHOD("get_track_count"), &CrashReplayRecorder::get_track_count);
	ClassDB::bind_method(D_METHOD("report_impact", "vehicle", "strength"), &CrashReplayRecorder::report_impact);
	ClassDB::bind_method(D_METHOD("request_clip", "focus"), &CrashReplayRecorder::request_clip);
	ClassDB::bind_method(D_METHOD("get_clip_count"), &CrashReplayRecorder::get_clip_count);
	ClassDB::bind_method(D_METHOD("get_clip_info", "index"), &CrashReplayRecorder::get_clip_info);
	ClassDB::bind_method(D_METHOD("delete_clip", "index"), &CrashReplayRecorder::delete_clip);
	ClassDB::bind_method(D_METHOD("clear_clips"), &CrashReplayRecorder::clear_clips);
	ClassDB::bind_method(D_METHOD("play_clip", "index"), &CrashReplayRecorder::play_clip);
	ClassDB::bind_method(D_METHOD("stop_playback"), &CrashReplayRecorder::stop_playback);
	ClassDB::bind_method(D_METHOD("is_playing"), &CrashReplayRecorder::is_playing);
	ClassDB::bind_method(D_METHOD("set_playback_paused", "value"), &CrashReplayRecorder::set_playback_paused);
	ClassDB::bind_method(D_METHOD("is_playback_paused"), &CrashReplayRecorder::is_playback_paused);
	ClassDB::bind_method(D_METHOD("seek", "seconds"), &CrashReplayRecorder::seek);
	ClassDB::bind_method(D_METHOD("get_playback_time"), &CrashReplayRecorder::get_playback_time);
	ClassDB::bind_method(D_METHOD("get_playback_duration"), &CrashReplayRecorder::get_playback_duration);
	ClassDB::bind_method(D_METHOD("set_shot", "shot"), &CrashReplayRecorder::set_shot);
	ClassDB::bind_method(D_METHOD("get_shot"), &CrashReplayRecorder::get_shot);
	ClassDB::bind_method(D_METHOD("next_shot"), &CrashReplayRecorder::next_shot);
	ClassDB::bind_method(D_METHOD("get_shot_name", "shot"), &CrashReplayRecorder::get_shot_name);
	ClassDB::bind_method(D_METHOD("get_focus_vehicle"), &CrashReplayRecorder::get_focus_vehicle);
	ClassDB::bind_method(D_METHOD("get_replay_camera"), &CrashReplayRecorder::get_replay_camera);

	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "record_hz", PROPERTY_HINT_RANGE, "10,60,1"), "set_record_hz", "get_record_hz");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "pre_seconds", PROPERTY_HINT_RANGE, "1,15,0.5"), "set_pre_seconds", "get_pre_seconds");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "post_seconds", PROPERTY_HINT_RANGE, "0.5,10,0.5"), "set_post_seconds", "get_post_seconds");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "crash_decel", PROPERTY_HINT_RANGE, "20,600,5"), "set_crash_decel", "get_crash_decel");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "min_speed", PROPERTY_HINT_RANGE, "0,30,0.5"), "set_min_speed", "get_min_speed");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "clip_gap", PROPERTY_HINT_RANGE, "0,30,0.5"), "set_clip_gap", "get_clip_gap");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_clips", PROPERTY_HINT_RANGE, "1,10,1"), "set_max_clips", "get_max_clips");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "auto_record"), "set_auto_record", "get_auto_record");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "replay_speed", PROPERTY_HINT_RANGE, "0.1,3,0.05"), "set_replay_speed", "get_replay_speed");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "cut_seconds", PROPERTY_HINT_RANGE, "0.5,6,0.1"), "set_cut_seconds", "get_cut_seconds");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "slowmo_scale", PROPERTY_HINT_RANGE, "0.05,1,0.05"), "set_slowmo_scale", "get_slowmo_scale");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "slowmo_window", PROPERTY_HINT_RANGE, "0,4,0.1"), "set_slowmo_window", "get_slowmo_window");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "shake_strength", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_shake_strength", "get_shake_strength");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "loop_playback"), "set_loop_playback", "get_loop_playback");

	ADD_SIGNAL(MethodInfo("crash_detected", PropertyInfo(Variant::OBJECT, "vehicle", PROPERTY_HINT_NODE_TYPE, "Node3D"), PropertyInfo(Variant::FLOAT, "strength")));
	ADD_SIGNAL(MethodInfo("clip_ready", PropertyInfo(Variant::INT, "index")));
	ADD_SIGNAL(MethodInfo("playback_started", PropertyInfo(Variant::INT, "index")));
	ADD_SIGNAL(MethodInfo("playback_stopped"));
	ADD_SIGNAL(MethodInfo("playback_progress", PropertyInfo(Variant::FLOAT, "time"), PropertyInfo(Variant::FLOAT, "duration")));
	ADD_SIGNAL(MethodInfo("shot_changed", PropertyInfo(Variant::INT, "shot")));
}

void CrashReplayRecorder::set_record_hz(float value) {
	record_hz = std::clamp(value, 10.0f, 60.0f);
	if (!playing) {
		_rebuild();
	}
}

void CrashReplayRecorder::set_pre_seconds(float value) {
	pre_seconds = std::clamp(value, 1.0f, 15.0f);
	if (!playing) {
		_rebuild();
	}
}

void CrashReplayRecorder::set_post_seconds(float value) {
	post_seconds = std::clamp(value, 0.5f, 10.0f);
	if (!playing) {
		_rebuild();
	}
}

void CrashReplayRecorder::set_max_clips(int value) {
	max_clips = std::clamp(value, 1, 10);
	while ((int)clips.size() > max_clips) {
		clips.erase(clips.begin());
	}
}

void CrashReplayRecorder::_rebuild() {
	ring_cap = std::max(8, (int)std::ceil((pre_seconds + post_seconds) * record_hz) + 3);
	ring_head = 0;
	ring_count = 0;
	record_accum = 0.0;
	pending = false;
	for (Track &track : tracks) {
		Node3D *node = Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(track.id));
		Transform3D xf = node != nullptr ? node->get_global_transform() : Transform3D();
		track.ring.assign(ring_cap, xf);
	}
}

int CrashReplayRecorder::_track_index(uint64_t id) const {
	for (size_t i = 0; i < tracks.size(); i++) {
		if (tracks[i].id == id) {
			return (int)i;
		}
	}
	return -1;
}

void CrashReplayRecorder::register_vehicle(Node3D *vehicle) {
	if (vehicle == nullptr || _track_index(vehicle->get_instance_id()) >= 0) {
		return;
	}
	if (ring_cap == 0) {
		_rebuild();
	}
	Track track;
	track.id = vehicle->get_instance_id();
	track.ring.assign(ring_cap, vehicle->get_global_transform());
	tracks.push_back(track);
}

void CrashReplayRecorder::unregister_vehicle(Node3D *vehicle) {
	if (vehicle == nullptr) {
		return;
	}
	int index = _track_index(vehicle->get_instance_id());
	if (index >= 0) {
		tracks.erase(tracks.begin() + index);
	}
}

void CrashReplayRecorder::clear_tracks() {
	tracks.clear();
	pending = false;
}

void CrashReplayRecorder::_record_frame() {
	for (size_t i = 0; i < tracks.size();) {
		Node3D *node = Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(tracks[i].id));
		if (node == nullptr || node->is_queued_for_deletion() || !node->is_inside_tree()) {
			tracks.erase(tracks.begin() + i);
			continue;
		}
		tracks[i].ring[ring_head] = node->get_global_transform();
		i++;
	}
	ring_head = (ring_head + 1) % ring_cap;
	ring_count = std::min(ring_count + 1, ring_cap);
	if (pending) {
		pending_left--;
		if (pending_left <= 0) {
			_finalize_clip();
		}
	}
}

void CrashReplayRecorder::_detect(double delta) {
	if (delta <= 0.0) {
		return;
	}
	bool can_trigger = auto_record && !pending && gap_timer <= 0.0;
	for (Track &track : tracks) {
		RigidBody3D *body = Object::cast_to<RigidBody3D>(UtilityFunctions::instance_from_id(track.id));
		if (body == nullptr) {
			continue;
		}
		Vector3 velocity = body->get_linear_velocity();
		Vector3 position = body->get_global_position();
		bool teleported = track.has_last && position.distance_to(track.last_position) > 3.0f;
		if (track.has_last && !teleported && can_trigger) {
			float change = (velocity - track.last_velocity).length();
			if (change / (float)delta >= crash_decel && track.last_velocity.length() >= min_speed) {
				_begin_crash(track.id, position, change);
				can_trigger = false;
			}
		}
		track.last_velocity = velocity;
		track.last_position = position;
		track.has_last = true;
	}
}

void CrashReplayRecorder::_begin_crash(uint64_t id, const Vector3 &position, float strength) {
	pending = true;
	pending_left = std::max(1, (int)std::ceil(post_seconds * record_hz));
	pending_focus = id;
	pending_position = position;
	pending_strength = strength;
	gap_timer = clip_gap + post_seconds;
	Node3D *node = Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(id));
	emit_signal("crash_detected", node, strength);
}

void CrashReplayRecorder::_finalize_clip() {
	pending = false;
	int pre_frames = (int)std::ceil(pre_seconds * record_hz);
	int post_frames = (int)std::ceil(post_seconds * record_hz);
	int count = std::min(ring_count, pre_frames + post_frames + 1);
	if (count < 3 || tracks.empty()) {
		return;
	}
	Clip clip;
	clip.hz = record_hz;
	clip.frames = count;
	clip.crash_frame = std::max(0, count - 1 - post_frames);
	clip.strength = pending_strength;
	clip.impact = pending_position;
	for (const Track &track : tracks) {
		std::vector<Transform3D> frames(count);
		for (int k = 0; k < count; k++) {
			int index = ((ring_head - count + k) % ring_cap + ring_cap) % ring_cap;
			frames[k] = track.ring[index];
		}
		if (track.id == pending_focus) {
			clip.focus = (int)clip.ids.size();
		}
		clip.ids.push_back(track.id);
		clip.data.push_back(std::move(frames));
	}
	clips.push_back(std::move(clip));
	while ((int)clips.size() > max_clips) {
		clips.erase(clips.begin());
	}
	emit_signal("clip_ready", (int)clips.size() - 1);
}

void CrashReplayRecorder::report_impact(Node3D *vehicle, float strength) {
	if (vehicle == nullptr || pending || playing || gap_timer > 0.0) {
		return;
	}
	_begin_crash(vehicle->get_instance_id(), vehicle->get_global_position(), strength);
}

bool CrashReplayRecorder::request_clip(Node3D *focus) {
	if (pending || playing || tracks.empty() || ring_count < 3) {
		return false;
	}
	Node3D *node = focus;
	if (node == nullptr) {
		node = Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(tracks[0].id));
	}
	if (node == nullptr) {
		return false;
	}
	_begin_crash(node->get_instance_id(), node->get_global_position(), 0.0f);
	return true;
}

Dictionary CrashReplayRecorder::get_clip_info(int index) const {
	Dictionary info;
	if (index < 0 || index >= (int)clips.size()) {
		return info;
	}
	const Clip &clip = clips[index];
	info["duration"] = (clip.frames - 1) / clip.hz;
	info["crash_time"] = clip.crash_frame / clip.hz;
	info["strength"] = clip.strength;
	info["vehicles"] = (int)clip.ids.size();
	info["focus"] = UtilityFunctions::instance_from_id(clip.ids[clip.focus]);
	return info;
}

void CrashReplayRecorder::delete_clip(int index) {
	if (playing || index < 0 || index >= (int)clips.size()) {
		return;
	}
	clips.erase(clips.begin() + index);
}

void CrashReplayRecorder::clear_clips() {
	if (!playing) {
		clips.clear();
	}
}

float CrashReplayRecorder::get_playback_duration() const {
	if (play_index < 0 || play_index >= (int)clips.size()) {
		return 0.0f;
	}
	return (clips[play_index].frames - 1) / clips[play_index].hz;
}

Node3D *CrashReplayRecorder::get_focus_vehicle() const {
	if (play_index < 0 || play_index >= (int)clips.size()) {
		return nullptr;
	}
	const Clip &clip = clips[play_index];
	return Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(clip.ids[clip.focus]));
}

Transform3D CrashReplayRecorder::_sample(const Clip &clip, int track, float t) const {
	const std::vector<Transform3D> &data = clip.data[track];
	float f = std::clamp(t * clip.hz, 0.0f, (float)(clip.frames - 1));
	int i0 = (int)f;
	int i1 = std::min(i0 + 1, clip.frames - 1);
	return data[i0].interpolate_with(data[i1], f - (float)i0);
}

float CrashReplayRecorder::_speed_at(float t) const {
	float speed = replay_speed;
	if (play_index >= 0 && play_index < (int)clips.size() && slowmo_window > 0.01f) {
		const Clip &clip = clips[play_index];
		float distance = std::abs(t - clip.crash_frame / clip.hz);
		float blend = smooth01(distance / slowmo_window);
		speed *= slowmo_scale + (1.0f - slowmo_scale) * blend;
	}
	return speed;
}

bool CrashReplayRecorder::play_clip(int index) {
	if (playing || index < 0 || index >= (int)clips.size() || !is_inside_tree()) {
		UtilityFunctions::push_warning(vformat("CrashReplayRecorder: play_clip(%d) refused (playing=%s, clips=%d)", index, playing ? "true" : "false", (int)clips.size()));
		return false;
	}
	const Clip &clip = clips[index];
	live_transforms.assign(clip.ids.size(), Transform3D());
	for (size_t i = 0; i < clip.ids.size(); i++) {
		Node3D *node = Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(clip.ids[i]));
		if (node != nullptr) {
			live_transforms[i] = node->get_global_transform();
		}
	}

	Camera3D *previous = get_viewport()->get_camera_3d();
	previous_cam = previous != nullptr ? previous->get_instance_id() : 0;
	replay_cam = memnew(Camera3D);
	add_child(replay_cam);
	if (previous != nullptr) {
		replay_cam->set_fov(previous->get_fov());
		replay_cam->set_near(previous->get_near());
		replay_cam->set_far(previous->get_far());
		replay_cam->set_cull_mask(previous->get_cull_mask());
		replay_cam->set_environment(previous->get_environment());
		replay_cam->set_attributes(previous->get_attributes());
		replay_cam->set_global_transform(previous->get_global_transform());
	}
	replay_cam->make_current();

	was_paused = get_tree()->is_paused();
	get_tree()->set_pause(true);
	previous_time_scale = Engine::get_singleton()->get_time_scale();
	Engine::get_singleton()->set_time_scale(1.0);

	playing = true;
	playback_paused = false;
	play_index = index;
	play_time = 0.0f;
	current_shot = -1;
	current_slot = -1;
	cam_valid = false;
	heading_valid = false;
	look_valid = false;
	focus_valid = false;
	set_process(true);
	_apply(0.0f);
	_update_camera(0.0f, 0.0f);
	UtilityFunctions::print(vformat("CrashReplayRecorder: replay started, clip %d, %d frames, %d vehicles", index, clip.frames, (int)clip.ids.size()));
	emit_signal("playback_started", index);
	return true;
}

void CrashReplayRecorder::stop_playback() {
	if (!playing) {
		return;
	}
	if (play_index >= 0 && play_index < (int)clips.size()) {
		const Clip &clip = clips[play_index];
		for (size_t i = 0; i < clip.ids.size() && i < live_transforms.size(); i++) {
			Node3D *node = Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(clip.ids[i]));
			if (node != nullptr) {
				node->set_global_transform(live_transforms[i]);
			}
		}
	}
	playing = false;
	playback_paused = false;
	set_process(false);
	if (replay_cam != nullptr) {
		replay_cam->queue_free();
		replay_cam = nullptr;
	}
	Camera3D *previous = Object::cast_to<Camera3D>(UtilityFunctions::instance_from_id(previous_cam));
	if (previous != nullptr) {
		previous->make_current();
	}
	Engine::get_singleton()->set_time_scale(previous_time_scale);
	if (is_inside_tree()) {
		get_tree()->set_pause(was_paused);
	}
	for (Track &track : tracks) {
		track.has_last = false;
	}
	gap_timer = 1.0;
	play_index = -1;
	live_transforms.clear();
	emit_signal("playback_stopped");
}

void CrashReplayRecorder::set_playback_paused(bool value) {
	playback_paused = value;
}

void CrashReplayRecorder::seek(float seconds) {
	if (!playing) {
		return;
	}
	play_time = std::clamp(seconds, 0.0f, get_playback_duration());
	_apply(play_time);
	_update_camera(play_time, 0.0f);
}

void CrashReplayRecorder::set_shot(int shot) {
	shot_override = shot < 0 ? -1 : std::min(shot, SHOT_COUNT - 1);
	current_slot = -1;
}

void CrashReplayRecorder::next_shot() {
	set_shot(shot_override + 1 >= SHOT_COUNT ? -1 : shot_override + 1);
}

String CrashReplayRecorder::get_shot_name(int shot) const {
	if (shot < 0 || shot >= SHOT_COUNT) {
		return "AUTO";
	}
	return SHOT_NAMES[shot];
}

void CrashReplayRecorder::_apply(float t) {
	if (play_index < 0 || play_index >= (int)clips.size()) {
		return;
	}
	const Clip &clip = clips[play_index];
	for (size_t i = 0; i < clip.ids.size(); i++) {
		Node3D *node = Object::cast_to<Node3D>(UtilityFunctions::instance_from_id(clip.ids[i]));
		if (node != nullptr) {
			node->set_global_transform(_sample(clip, (int)i, t));
		}
	}
}

int CrashReplayRecorder::_shot_for(int slot) const {
	if (shot_override >= 0) {
		return shot_override;
	}
	return SHOT_SEQUENCE[slot % SHOT_COUNT];
}

void CrashReplayRecorder::_enter_shot(int shot, int slot, float t) {
	const Clip &clip = clips[play_index];
	Transform3D focus = _sample(clip, clip.focus, t);
	Vector3 heading = heading_valid ? heading_smooth : Vector3(0.0f, 0.0f, -1.0f);
	Vector3 right = heading.cross(UP);
	Vector3 p = focus.origin;

	current_shot = shot;
	current_slot = slot;
	shot_start = t;
	shot_side = (slot % 2 == 0) ? 1.0f : -1.0f;
	shot_phase = (float)UtilityFunctions::randf() * 6.2831853f;
	cam_valid = false;
	look_valid = false;

	switch (shot) {
		case 1:
			shot_anchor = p + right * shot_side * 9.0f + UP * 1.4f;
			break;
		case 2:
			shot_anchor = p + heading * 13.0f + UP * 0.55f;
			break;
		case 3:
			shot_anchor = clip.impact + right * shot_side * 4.5f - heading * 3.0f + UP * 1.7f;
			break;
		default:
			shot_anchor = p;
			break;
	}
	emit_signal("shot_changed", shot);
}

void CrashReplayRecorder::_update_camera(float t, float dt) {
	if (replay_cam == nullptr || play_index < 0 || play_index >= (int)clips.size()) {
		return;
	}
	const Clip &clip = clips[play_index];
	Transform3D focus = _sample(clip, clip.focus, t);
	if (!focus_valid) {
		focus_smooth = focus.origin;
		focus_valid = true;
	} else if (dt > 0.0f) {
		focus_smooth = focus_smooth.lerp(focus.origin, 1.0f - std::exp(-10.0f * dt));
	} else {
		focus_smooth = focus.origin;
	}
	Vector3 p = focus_smooth;
	Vector3 ahead = _sample(clip, clip.focus, std::min(t + 0.25f, get_playback_duration())).origin;
	Vector3 behind = _sample(clip, clip.focus, std::max(t - 0.25f, 0.0f)).origin;
	Vector3 raw = ahead - behind;
	raw.y = 0.0f;
	if (raw.length() >= 0.3f) {
		raw = raw.normalized();
		if (!heading_valid) {
			heading_smooth = raw;
			heading_valid = true;
		} else if (dt > 0.0f) {
			Vector3 mixed = heading_smooth.lerp(raw, 1.0f - std::exp(-3.0f * dt));
			heading_smooth = mixed.length() > 0.001f ? mixed.normalized() : raw;
		}
	} else if (!heading_valid) {
		Vector3 fallback = -focus.basis.get_column(2);
		fallback.y = 0.0f;
		heading_smooth = fallback.length() > 0.001f ? fallback.normalized() : Vector3(0.0f, 0.0f, -1.0f);
		heading_valid = true;
	}
	Vector3 heading = heading_smooth;
	int slot = shot_override >= 0 ? 0 : (int)(t / std::max(cut_seconds, 0.3f));
	int shot = _shot_for(slot);
	if (shot != current_shot || slot != current_slot) {
		_enter_shot(shot, slot, t);
	}

	Vector3 right = heading.cross(UP);

	float crash_t = clip.crash_frame / clip.hz;
	float shot_time = std::max(0.0f, t - shot_start);
	Vector3 look = p + UP * 0.8f;
	Vector3 pos = shot_anchor;

	switch (shot) {
		case 0: {
			Vector3 desired = p - heading * 7.0f + UP * 2.4f;
			if (!cam_valid) {
				cam_position = desired;
				cam_valid = true;
			} else {
				cam_position = cam_position.lerp(desired, 1.0f - std::exp(-6.0f * dt));
			}
			pos = cam_position;
		} break;
		case 1:
		case 2:
			break;
		case 3: {
			Vector3 impact_look = clip.impact + UP * 0.7f;
			Vector3 toward = (impact_look - shot_anchor).normalized();
			pos = shot_anchor + toward * std::min(shot_time * 0.6f, 2.0f);
			look = impact_look.lerp(p + UP * 0.8f, smooth01((t - crash_t) / 1.2f));
		} break;
		case 4:
			pos = p + Vector3(std::cos(shot_phase + shot_time * 0.7f), 0.0f, std::sin(shot_phase + shot_time * 0.7f)) * 8.0f + UP * 2.6f;
			break;
		default:
			pos = p + UP * 16.0f + right * 4.0f;
			break;
	}

	if (!look_valid) {
		cam_look = look;
		look_valid = true;
	} else if (dt > 0.0f) {
		cam_look = cam_look.lerp(look, 1.0f - std::exp(-12.0f * dt));
	}
	look = cam_look;

	float amp = shake_strength * smooth01(1.0f - std::abs(t - crash_t) / 0.6f);
	if (amp > 0.0f) {
		pos += Vector3(std::sin(t * 43.0f), std::sin(t * 57.0f + 1.3f), std::sin(t * 49.0f + 2.1f)) * amp;
	}

	Vector3 direction = look - pos;
	if (direction.length_squared() < 0.0001f) {
		direction = -heading;
	}
	if (std::abs(direction.normalized().y) > 0.999f) {
		direction += heading * 0.05f;
	}
	if (!replay_cam->is_current()) {
		replay_cam->make_current();
	}
	replay_cam->set_global_transform(Transform3D(Basis::looking_at(direction, UP), pos));

	float target_fov = SHOT_FOV[shot];
	float current_fov = replay_cam->get_fov();
	replay_cam->set_fov(dt > 0.0f ? current_fov + (target_fov - current_fov) * (1.0f - std::exp(-4.0f * dt)) : target_fov);
}

void CrashReplayRecorder::_ready() {
	if (Engine::get_singleton()->is_editor_hint()) {
		return;
	}
	set_process_mode(Node::PROCESS_MODE_ALWAYS);
	set_process(false);
	set_physics_process(true);
	if (ring_cap == 0) {
		_rebuild();
	}
}

void CrashReplayRecorder::_physics_process(double delta) {
	if (Engine::get_singleton()->is_editor_hint() || playing || !is_inside_tree() || get_tree()->is_paused()) {
		return;
	}
	if (gap_timer > 0.0) {
		gap_timer = std::max(0.0, gap_timer - delta);
	}
	if (tracks.empty()) {
		return;
	}
	_detect(delta);
	record_accum += delta;
	double step = 1.0 / record_hz;
	int guard = 4;
	while (record_accum >= step && guard-- > 0) {
		record_accum -= step;
		_record_frame();
	}
}

void CrashReplayRecorder::_process(double delta) {
	if (!playing) {
		return;
	}
	double scale = Engine::get_singleton()->get_time_scale();
	float dt = (float)(scale > 0.001 ? delta / scale : delta);
	if (!playback_paused) {
		play_time += dt * _speed_at(play_time);
		float duration = get_playback_duration();
		if (play_time >= duration) {
			if (loop_playback) {
				play_time = 0.0f;
				current_slot = -1;
			} else {
				play_time = duration;
				_apply(play_time);
				UtilityFunctions::print("CrashReplayRecorder: replay finished");
				stop_playback();
				return;
			}
		}
	}
	_apply(play_time);
	_update_camera(play_time, dt);
	emit_signal("playback_progress", play_time, get_playback_duration());
}

void CrashReplayRecorder::_notification(int what) {
	if (what == NOTIFICATION_EXIT_TREE && playing) {
		stop_playback();
	}
}
