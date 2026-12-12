#pragma once

#include "whale/editor/Sequence.h"

#include <filesystem>
#include <functional>
#include <span>
#include <string>
#include <utility>

namespace whale {
class Scene;
}

namespace whale::editor {

class UndoStack;

// ("Dataflow: fix undo not restoring
// deleted variables/sub-graphs

//   * snapshot the object before mutating it,
//   * mark the document dirty only when it really changed,
//   * drop a zero-delta record rather than leave an empty undo step, without
//     cancelling any transaction that encloses the no-op, and
//   * refresh the view after undo -- Whale needs no separate refresh because the
//     undo/redo closures assign `sequence_` directly (the document is the view).
//
// Process-wide opt-in switch, default OFF. With the gate off `Sequencer::transact`
// keeps its legacy behavior byte-for-byte; no authoring call site, ABI, on-disk,
// or wire format changes. Hosts and tests opt in explicitly.
void set_sequencer_transaction_integrity_enabled(bool enabled) noexcept;
[[nodiscard]] bool sequencer_transaction_integrity_enabled() noexcept;

// Editor-facing sequencer service. Owns the authored sequence, drives the edit world
// while previewing, drives a PIE clone by name, and records every authoring mutation as
// one undo transaction. Playback never enters the undo stack.
class Sequencer {
public:
    Sequencer(Scene& scene, UndoStack& undo);

    Sequencer(const Sequencer&) = delete;
    Sequencer& operator=(const Sequencer&) = delete;

    [[nodiscard]] Sequence& sequence() noexcept { return sequence_; }
    [[nodiscard]] const Sequence& sequence() const noexcept { return sequence_; }
    [[nodiscard]] SequencePlayer& player() noexcept { return player_; }
    [[nodiscard]] const SequencePlayer& player() const noexcept { return player_; }

    [[nodiscard]] bool dirty() const noexcept { return dirty_; }
    void mark_clean() noexcept { dirty_ = false; }
    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }
    void set_path(std::filesystem::path path) { path_ = std::move(path); }

    [[nodiscard]] bool save(const std::filesystem::path& path, std::string* error = nullptr);
    [[nodiscard]] bool load(const std::filesystem::path& path, std::string* error = nullptr);
    // Replaces the document with an empty sequence; playback is stopped and the undo
    // stack is left to the caller.
    void reset();

    // Editor playback. play() binds against the edit world and snapshots transforms;
    // stop() puts them back exactly.
    void play();
    void pause();
    void resume();
    void stop();
    void seek(i64 tick);
    void update(f32 delta_seconds);
    [[nodiscard]] bool active() const noexcept { return playing_; }
    [[nodiscard]] bool paused() const noexcept { return playing_ && player_.paused(); }
    [[nodiscard]] i64 tick() const noexcept { return player_.tick(); }

    // PIE playback. The clone allocated fresh entity ids, so bindings resolve by name.
    void begin_pie(Scene& play_scene);
    void update_pie(f32 delta_seconds);
    void end_pie();
    [[nodiscard]] bool pie_active() const noexcept { return pie_active_; }

    // Authoring commands. Each is one undo entry named for the history panel.
    [[nodiscard]] u64 add_binding(Entity entity, std::string name = {});
    // Creates a binding and its first track as ONE undo step (edit batch):
    // undoing removes both, and a failed track creation rolls the binding
    // back. Returns the binding id, or 0 with everything rolled back.
    [[nodiscard]] u64 add_binding_and_track(Entity entity, SequenceTrackKind kind,
                                            std::string name = {},
                                            u64* out_track_id = nullptr);
    // Creates one binding+track per entity as ONE undo step for the whole
    // set (edit batch over the primitives above; batches do not nest, so
    // this is the multi-entity form of add_binding_and_track). Any failure
    // rolls every addition back. Returns how many entities were bound.
    [[nodiscard]] usize add_bindings_and_tracks(std::span<const Entity> entities,
                                                SequenceTrackKind kind);
    bool remove_binding(u64 binding_id);
    // Removes every binding (and its tracks) in one undo step. Global
    // tracks (binding 0: camera cuts, global events/clips) survive, but
    // camera cuts referencing the removed bindings are dropped with them.
    // Returns false without recording anything when there are no bindings.
    bool clear_bindings();
    [[nodiscard]] u64 add_track(u64 binding_id, SequenceTrackKind kind);
    // Adds (or finds) a track of `kind` on every binding as ONE undo step
    // (edit batch over add_track). CameraCut tracks are sequence-global,
    // not per-binding, so they are refused here. Any failure rolls the
    // whole set back. Returns how many bindings gained the track.
    [[nodiscard]] usize add_track_all(SequenceTrackKind kind);
    bool remove_track(u64 track_id);
    // Removes every track belonging to `binding_id` as ONE undo step
    // (edit batch over remove_track; binding 0 selects the global tracks).
    // Any failure rolls the whole set back. Returns how many tracks were
    // removed.
    [[nodiscard]] usize remove_tracks_for_binding(u64 binding_id);
    bool key_transform(u64 binding_id, i64 tick,
                       SequenceInterpolation interpolation = SequenceInterpolation::Linear);
    // Keys every binding's transform at `tick` as ONE undo step (edit
    // batch over key_transform; batches do not nest). Any failure rolls
    // the whole set back. Returns how many bindings were keyed.
    [[nodiscard]] usize key_transform_all(i64 tick,
                                          SequenceInterpolation interpolation =
                                              SequenceInterpolation::Linear);
    bool key_event(u64 binding_id, i64 tick, std::string name, std::string payload = {});
    // Keys the same event on every binding as ONE undo step (edit batch
    // over key_event). Any failure rolls the whole set back. Returns how
    // many bindings were keyed.
    [[nodiscard]] usize key_event_all(i64 tick, std::string name, std::string payload = {});
    bool key_camera_cut(u64 camera_binding, i64 start_tick, i64 end_tick,
                        i64 blend_ticks = 0);
    bool key_audio(u64 binding_id, i64 start_tick, i64 duration_ticks, std::string asset,
                   f32 volume = 1.0f, f32 pitch = 1.0f);
    // Adds the same audio clip to every binding as ONE undo step (edit
    // batch over key_audio). Any failure rolls the whole set back.
    // Returns how many bindings received the clip.
    [[nodiscard]] usize key_audio_all(i64 start_tick, i64 duration_ticks, std::string asset,
                                      f32 volume = 1.0f, f32 pitch = 1.0f);
    bool move_transform_key(u64 track_id, i64 from_tick, i64 to_tick);
    // Moves the transform key at `from_tick` to `to_tick` on every
    // transform track that has one there, as ONE undo step (edit batch
    // over move_transform_key). Tracks without a key at `from_tick` are
    // skipped; any failure rolls the whole set back. Returns how many
    // tracks had their key moved.
    [[nodiscard]] usize move_transform_key_all(i64 from_tick, i64 to_tick);
    bool delete_transform_key(u64 track_id, i64 tick);
    // Deletes the transform key at `tick` from every transform track that
    // has one, as ONE undo step (edit batch over delete_transform_key).
    // Tracks without a key at the tick are skipped. Returns how many
    // tracks lost their key.
    [[nodiscard]] usize delete_transform_key_all(i64 tick);
    bool set_transform_interpolation(u64 track_id, i64 tick,
                                     SequenceInterpolation interpolation);
    // Sets the interpolation of the transform key at `tick` on every
    // transform track that has one, as ONE undo step (edit batch over
    // set_transform_interpolation). Tracks without a key at the tick are
    // skipped. Returns how many keys were updated.
    [[nodiscard]] usize set_transform_interpolation_all(i64 tick,
                                                        SequenceInterpolation interpolation);
    bool set_binding_name(u64 binding_id, std::string name);

    [[nodiscard]] u64 binding_for_entity(Entity entity) const;

private:
    bool transact(std::string name, const std::function<bool(Sequence&)>& edit);
    [[nodiscard]] SequenceTrack* find_or_create_track(Sequence& sequence, u64 binding_id,
                                                      SequenceTrackKind kind);

    Scene& scene_;
    UndoStack& undo_;
    Sequence sequence_;
    SequencePlayer player_;
    SequencePlayer pie_player_;
    std::filesystem::path path_;
    bool dirty_ = false;
    bool playing_ = false;
    bool pie_active_ = false;
};

} // namespace whale::editor
