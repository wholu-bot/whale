// FFI smoke test for the Rust relay bridge (WHALE_RELAY_RUST_BRIDGE).
//
// Drives one full tick lifecycle through the C ABI in RelayFfi.h: create a
// manager, subscribe a stream before opening the tick (a stream created
// inside an open tick does not close that tick), create an entity, write a
// component, close the tick, and read the payload back from the retained
// snapshot. Null handles must degrade to safe defaults, never crash.

#include "whale/relay/RelayFfi.h"

#include <array>
#include <cstdint>
#include <cstdio>

namespace {

int failures = 0;

void check(bool condition, const char* what) {
    if (!condition) {
        std::fprintf(stderr, "ffi_smoke: check failed: %s\n", what);
        ++failures;
    }
}

constexpr std::uint32_t kInvalidTick = 0xFFFFFFFFu;
constexpr std::uint32_t kInvalidSlot = 0xFFFFFFFFu;

struct VisitLog {
    int count = 0;
    std::uint32_t slot = 0;
    std::uint32_t generation = 0;
    std::uint32_t version = 0;
    std::uint32_t tick = 0;
};

void collect_visit(void* ctx, std::uint32_t slot, std::uint32_t generation, std::uint32_t version,
                   std::uint32_t tick) {
    auto* log = static_cast<VisitLog*>(ctx);
    ++log->count;
    log->slot = slot;
    log->generation = generation;
    log->version = version;
    log->tick = tick;
}

} // namespace

int main() {
    void* manager = whale_relay_manager_create();
    check(manager != nullptr, "manager created");
    check(whale_relay_lane_count(manager) == 0, "no lanes used yet");
    check(!whale_relay_lane_begin_tick(manager, 999), "invalid lane cannot begin a tick");

    void* stream = whale_relay_subscribe(manager, 1, 42);
    check(stream != nullptr, "stream subscribed");
    check(whale_relay_stream_is_valid(stream), "stream is valid");
    check(whale_relay_lane_stream_count(manager, 1) == 1, "lane has one stream");
    check(whale_relay_lane_has_stream(manager, 1, 42), "lane has stream 42");
    check(!whale_relay_lane_has_stream(manager, 1, 43), "lane lacks stream 43");
    check(whale_relay_stream_oldest_retained(stream) == kInvalidTick, "nothing retained yet");

    check(whale_relay_lane_begin_tick(manager, 1), "tick opens");
    check(whale_relay_lane_count(manager) == 1, "one lane used");
    check(whale_relay_lane_is_open(manager, 1), "lane is open");
    check(whale_relay_lane_open_index(manager, 1) == 1, "first tick index is 1");
    check(!whale_relay_lane_fused(manager, 1), "lane is not fused");

    void* entity = whale_relay_stream_create_entity(stream);
    check(entity != nullptr, "entity handle created");
    check(whale_relay_entity_is_valid(entity), "entity is valid");
    check(whale_relay_entity_slot(entity) == 0, "first entity takes slot 0");
    check(whale_relay_entity_generation(entity) == 1, "first generation is 1");

    const std::array<std::uint8_t, 3> payload{9, 8, 7};
    check(whale_relay_stream_set_component(stream, entity, 7, payload.data(), payload.size()),
          "component written");
    check(!whale_relay_stream_set_component(stream, entity, 7, nullptr, 3),
          "null payload with length is rejected");

    const std::uint32_t consumer = whale_relay_lane_add_consumer(manager, 1, 2);
    check(consumer != whale_relay_invalid_lane(), "consumer added");
    check(whale_relay_lane_consumer_count(manager, 1) == 1, "one consumer");
    check(whale_relay_lane_oldest_consumer_floor(manager, 1) == 2, "oldest floor is 2");
    check(whale_relay_lane_set_consumer_floor(manager, 1, consumer, 1), "floor lowered to 1");
    check(whale_relay_lane_oldest_consumer_floor(manager, 1) == 1, "oldest floor is 1");
    check(!whale_relay_lane_set_consumer_floor(manager, 1, 9999, 0), "bogus consumer rejected");

    check(whale_relay_lane_end_tick(manager, 1, 1.5, false), "tick closes");
    check(!whale_relay_lane_is_open(manager, 1), "lane closed");
    check(whale_relay_lane_open_index(manager, 1) == kInvalidTick, "no open index after close");
    check(whale_relay_stream_oldest_retained(stream) == 1, "oldest retained is tick 1");
    check(whale_relay_stream_newest_retained(stream) == 1, "newest retained is tick 1");
    check(whale_relay_stream_retained_count(stream) == 1, "one retained tick");
    // Marker-only in both implementations: raising the floor alone does
    // not retire anything (consumer floors drive retirement at tick close).
    whale_relay_stream_set_retained_floor(stream, 5);
    check(whale_relay_stream_retained_count(stream) == 1, "floor marker retires nothing alone");

    std::array<std::uint8_t, 8> out{};
    std::size_t needed = 0;
    check(whale_relay_stream_component_at(stream, 1, 0, 1, 7, out.data(), out.size(), &needed),
          "component reads back");
    check(needed == payload.size(), "needed reports the payload size");
    check(out[0] == payload[0] && out[1] == payload[1] && out[2] == payload[2], "payload bytes match");
    check(!whale_relay_stream_component_at(stream, 1, 0, 1, 8, out.data(), out.size(), &needed),
          "unknown component type misses");

    check(whale_relay_stream_entity_present_at(stream, 1, 0, 1), "entity present at tick 1");
    check(whale_relay_stream_entity_created_at(stream, 1, 0, 1), "entity created at tick 1");
    check(!whale_relay_stream_entity_released_at(stream, 1, 0, 1), "entity not released at tick 1");
    check(whale_relay_stream_entity_version_at(stream, 1, 0, 1) == 1, "one component version");
    check(whale_relay_stream_entity_generation_at(stream, 0) == 1, "generation at slot 0 is 1");
    check(whale_relay_stream_entity_capacity(stream) == 1, "stream capacity is 1");
    check(!whale_relay_stream_entity_present_at(stream, 1, 0, 99), "wrong generation is absent");

    double tick_time = 0.0;
    std::uint32_t delta_count = 0;
    check(whale_relay_stream_tick_at(stream, 1, &tick_time, &delta_count), "tick 1 found");
    check(tick_time == 1.5, "tick time is the producer close time");
    check(delta_count == 1, "tick 1 has one delta");
    check(!whale_relay_stream_tick_at(stream, 99, &tick_time, &delta_count), "tick 99 absent");

    WhaleRelayComponentDeltaView view{};
    std::array<std::uint8_t, 8> delta_out{};
    std::size_t delta_needed = 0;
    check(
        whale_relay_stream_tick_delta(stream, 1, 0, &view, delta_out.data(), delta_out.size(), &delta_needed),
        "delta 0 found");
    check(view.ty == 7 && view.slot == 0 && view.generation == 1 && view.version == 1 &&
              view.payload_len == 3,
          "delta metadata matches");
    check(delta_needed == 3 && delta_out[0] == payload[0] && delta_out[2] == payload[2],
          "delta payload matches");
    check(!whale_relay_stream_tick_delta(stream, 1, 9, &view, delta_out.data(), delta_out.size(),
                                         &delta_needed),
          "delta 9 absent");

    check(whale_relay_entity_release(entity), "entity releases");
    check(!whale_relay_entity_is_valid(entity), "released entity is invalid");
    check(whale_relay_entity_slot(entity) == kInvalidSlot, "released entity has no slot");
    // The port stamps the release with the stream's last open index (1).
    check(whale_relay_stream_entity_released_at(stream, 1, 0, 1), "entity released at tick 1");
    check(!whale_relay_stream_entity_present_at(stream, 1, 0, 1), "entity gone after release");

    check(whale_relay_lane_remove_consumer(manager, 1, consumer), "consumer removed");
    check(whale_relay_lane_consumer_count(manager, 1) == 0, "no consumers left");
    check(!whale_relay_lane_remove_consumer(manager, 1, consumer), "double remove fails");

    void* frame = whale_relay_consumer_frame_create(manager);
    check(frame != nullptr, "consumer frame created");
    whale_relay_consumer_frame_subscribe(frame, 1, 42);
    whale_relay_consumer_frame_begin(frame);
    double pinned_time = 0.0;
    std::uint32_t pinned_index = 0;
    check(whale_relay_consumer_frame_pinned(frame, 1, &pinned_time, &pinned_index),
          "lane 1 has a pinned tick");
    check(pinned_index == 1 && pinned_time == 1.5, "pinned tick is tick 1 at t=1.5");
    check(whale_relay_consumer_frame_target(frame, &pinned_time, &pinned_index), "frame target is valid");
    check(pinned_index == 1 && pinned_time == 1.5, "target is the pinned tick");
    // Entity was created, written and released inside tick 1: at the pinned
    // tick Valid=0 (released at 1), Dirty/Created/Deleted=1.
    const struct {
        std::uint8_t window;
        std::uint32_t expected;
        const char* label;
    } window_cases[] = {{0, 0, "Valid"}, {1, 1, "Dirty"}, {2, 1, "Created"}, {3, 1, "Deleted"}};
    for (const auto& window_case : window_cases) {
        VisitLog visits;
        const std::uint32_t visited =
            whale_relay_consumer_frame_for_each(frame, 1, 42, window_case.window, &collect_visit, &visits);
        check(visited == window_case.expected, window_case.label);
        check(static_cast<std::uint32_t>(visits.count) == window_case.expected, window_case.label);
        if (window_case.expected == 1) {
            check(visits.slot == 0 && visits.generation == 1 && visits.version == 1 && visits.tick == 1,
                  window_case.label);
        }
    }
    check(whale_relay_consumer_frame_for_each(frame, 1, 42, 99, &collect_visit, nullptr) == 0,
          "unknown window visits nothing");
    check(!whale_relay_consumer_frame_pinned(frame, 7, &pinned_time, &pinned_index),
          "unknown lane has no pinned tick");
    whale_relay_consumer_frame_end(frame);
    whale_relay_consumer_frame_unsubscribe(frame, 1, 42);
    whale_relay_consumer_frame_begin(frame);
    check(!whale_relay_consumer_frame_target(frame, &pinned_time, &pinned_index),
          "no target after unsubscribe");
    whale_relay_free_consumer_frame(frame);

    // Reserve inside an open tick: the stream still closes that tick.
    check(whale_relay_lane_begin_tick(manager, 3), "lane 3 tick opens");
    void* reserved = whale_relay_reserve(manager, 3, 9);
    check(reserved != nullptr && whale_relay_stream_is_valid(reserved), "stream reserved");
    void* reserved_entity = whale_relay_stream_create_entity(reserved);
    check(whale_relay_entity_is_valid(reserved_entity), "reserved entity is valid");
    const std::array<std::uint8_t, 2> reserved_payload{4, 5};
    check(whale_relay_stream_set_component(reserved, reserved_entity, 3, reserved_payload.data(),
                                           reserved_payload.size()),
          "reserved component written");
    check(whale_relay_lane_end_tick(manager, 3, 2.5, false), "lane 3 tick closes");
    check(whale_relay_stream_retained_count(reserved) == 1, "reserved stream retained tick 1");
    check(whale_relay_stream_newest_retained(reserved) == 1, "reserved newest is tick 1");
    whale_relay_lane_retire_below_for_test(manager, 3, 2);
    check(whale_relay_stream_retained_count(reserved) == 0, "retire-below drops tick 1");
    check(whale_relay_stream_oldest_retained(reserved) == kInvalidTick, "nothing retained after retire");
    whale_relay_free_entity(reserved_entity);
    whale_relay_free_stream(reserved);

    // Consuming release through the stream on a fresh tick of lane 1. The
    // handle is owned by the call afterwards and is never freed here.
    check(whale_relay_lane_begin_tick(manager, 1), "lane 1 tick 2 opens");
    void* second = whale_relay_stream_create_entity(stream);
    check(whale_relay_entity_is_valid(second), "second entity is valid");
    check(whale_relay_stream_release_entity(stream, second), "stream releases the entity");
    check(whale_relay_lane_end_tick(manager, 1, 2.5, false), "lane 1 tick 2 closes");
    const std::uint32_t slot0_generation = whale_relay_stream_entity_generation_at(stream, 0);
    check(!whale_relay_stream_entity_present_at(stream, 2, 0, slot0_generation),
          "released entity is absent at tick 2");

    whale_relay_free_entity(entity);
    whale_relay_free_stream(stream);
    whale_relay_free_manager(manager);

    // Null handles degrade to safe defaults instead of crashing.
    check(whale_relay_lane_count(nullptr) == 0, "null manager has no lanes");
    check(!whale_relay_lane_begin_tick(nullptr, 0), "null manager cannot begin");
    check(!whale_relay_stream_is_valid(nullptr), "null stream is invalid");
    check(whale_relay_stream_create_entity(nullptr) == nullptr, "null stream creates nothing");
    check(whale_relay_stream_oldest_retained(nullptr) == kInvalidTick, "null stream retains nothing");
    check(whale_relay_lane_add_consumer(nullptr, 0, 0) == 0xFFFFFFFFu, "null manager adds no consumer");
    check(whale_relay_lane_consumer_count(nullptr, 0) == 0, "null manager has no consumers");
    check(!whale_relay_stream_entity_present_at(nullptr, 0, 0, 0), "null stream has no entities");
    check(whale_relay_stream_entity_capacity(nullptr) == 0, "null stream capacity is 0");
    check(!whale_relay_stream_tick_at(nullptr, 0, nullptr, nullptr), "null stream has no ticks");
    check(whale_relay_consumer_frame_create(nullptr) == nullptr, "null manager makes no frame");
    check(whale_relay_reserve(nullptr, 0, 1) == nullptr, "null manager reserves nothing");
    check(whale_relay_consumer_frame_for_each(nullptr, 0, 1, 0, nullptr, nullptr) == 0,
          "null frame visits nothing");
    check(whale_relay_lane_stream_count(nullptr, 0) == 0, "null manager has no streams");
    check(!whale_relay_lane_has_stream(nullptr, 0, 1), "null manager has no stream 1");
    whale_relay_stream_set_retained_floor(nullptr, 3);
    check(!whale_relay_stream_release_entity(nullptr, nullptr), "null release fails cleanly");
    whale_relay_lane_retire_below_for_test(nullptr, 0, 1);
    check(whale_relay_invalid_lane() == 0xFFFFFFFFu, "invalid lane sentinel");

    return failures == 0 ? 0 : 1;
}
