#pragma once

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/node3d.hpp>
#include <godot_cpp/variant/array.hpp>
#include <godot_cpp/variant/dictionary.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <vector>

namespace godot {

class CrashReplayRecorder : public Node {
	GDCLASS(CrashReplayRecorder, Node)

private:
	struct Track {
		uint64_t id = 0;
		std::vector<Transform3D> ring;
		Vector3 last_velocity;
		Vector3 last_position;
		bool has_last = false;
	};

	struct Clip {
		float hz = 30.0f;
		int frames = 0;
		int crash_frame = 0;
		int focus = 0;
		float strength = 0.0f;
		Vector3 impact;
		std::vector<uint64_t> ids;
		std::vector<std::vector<Transform3D>> data;
	};

	float record_hz = 30.0f;
	float pre_seconds = 4.0f;
	float post_seconds = 2.5f;
	float crash_decel = 140.0f;
	float min_speed = 3.0f;
	float clip_gap = 5.0f;
	int max_clips = 3;
	bool auto_record = true;
	float replay_speed = 1.0f;
	float cut_seconds = 1.8f;
	float slowmo_scale = 0.2f;
	float slowmo_window = 1.4f;
	float shake_strength = 0.08f;
	bool loop_playback = false;

	std::vector<Track> tracks;
	std::vector<Clip> clips;
	int ring_cap = 0;
	int ring_head = 0;
	int ring_count = 0;
	double record_accum = 0.0;
	double gap_timer = 0.0;

	bool pending = false;
	int pending_left = 0;
	uint64_t pending_focus = 0;
	Vector3 pending_position;
	float pending_strength = 0.0f;

	bool playing = false;
	bool playback_paused = false;
	int play_index = -1;
	float play_time = 0.0f;
	int shot_override = -1;
	int current_shot = -1;
	int current_slot = -1;
	float shot_start = 0.0f;
	float shot_side = 1.0f;
	float shot_phase = 0.0f;
	Vector3 shot_anchor;
	Vector3 cam_position;
	bool cam_valid = false;
	Vector3 heading_smooth = Vector3(0.0f, 0.0f, -1.0f);
	bool heading_valid = false;
	Vector3 cam_look;
	bool look_valid = false;
	Vector3 focus_smooth;
	bool focus_valid = false;
	Camera3D *replay_cam = nullptr;
	uint64_t previous_cam = 0;
	bool was_paused = false;
	double previous_time_scale = 1.0;
	std::vector<Transform3D> live_transforms;

	void _rebuild();
	int _track_index(uint64_t id) const;
	void _record_frame();
	void _detect(double delta);
	void _begin_crash(uint64_t id, const Vector3 &position, float strength);
	void _finalize_clip();
	float _speed_at(float t) const;
	Transform3D _sample(const Clip &clip, int track, float t) const;
	void _apply(float t);
	void _update_camera(float t, float dt);
	int _shot_for(int slot) const;
	void _enter_shot(int shot, int slot, float t);

protected:
	static void _bind_methods();

public:
	void set_record_hz(float value);
	float get_record_hz() const { return record_hz; }
	void set_pre_seconds(float value);
	float get_pre_seconds() const { return pre_seconds; }
	void set_post_seconds(float value);
	float get_post_seconds() const { return post_seconds; }
	void set_crash_decel(float value) { crash_decel = value; }
	float get_crash_decel() const { return crash_decel; }
	void set_min_speed(float value) { min_speed = value; }
	float get_min_speed() const { return min_speed; }
	void set_clip_gap(float value) { clip_gap = value; }
	float get_clip_gap() const { return clip_gap; }
	void set_max_clips(int value);
	int get_max_clips() const { return max_clips; }
	void set_auto_record(bool value) { auto_record = value; }
	bool get_auto_record() const { return auto_record; }
	void set_replay_speed(float value) { replay_speed = value; }
	float get_replay_speed() const { return replay_speed; }
	void set_cut_seconds(float value) { cut_seconds = value; }
	float get_cut_seconds() const { return cut_seconds; }
	void set_slowmo_scale(float value) { slowmo_scale = value; }
	float get_slowmo_scale() const { return slowmo_scale; }
	void set_slowmo_window(float value) { slowmo_window = value; }
	float get_slowmo_window() const { return slowmo_window; }
	void set_shake_strength(float value) { shake_strength = value; }
	float get_shake_strength() const { return shake_strength; }
	void set_loop_playback(bool value) { loop_playback = value; }
	bool get_loop_playback() const { return loop_playback; }

	void register_vehicle(Node3D *vehicle);
	void unregister_vehicle(Node3D *vehicle);
	void clear_tracks();
	int get_track_count() const { return (int)tracks.size(); }

	void report_impact(Node3D *vehicle, float strength);
	bool request_clip(Node3D *focus);
	int get_clip_count() const { return (int)clips.size(); }
	Dictionary get_clip_info(int index) const;
	void delete_clip(int index);
	void clear_clips();

	bool play_clip(int index);
	void stop_playback();
	bool is_playing() const { return playing; }
	void set_playback_paused(bool value);
	bool is_playback_paused() const { return playback_paused; }
	void seek(float seconds);
	float get_playback_time() const { return play_time; }
	float get_playback_duration() const;
	void set_shot(int shot);
	int get_shot() const { return shot_override; }
	void next_shot();
	String get_shot_name(int shot) const;
	Node3D *get_focus_vehicle() const;
	Camera3D *get_replay_camera() const { return replay_cam; }

	void _ready() override;
	void _physics_process(double delta) override;
	void _process(double delta) override;
	void _notification(int what);
};

} // namespace godot
