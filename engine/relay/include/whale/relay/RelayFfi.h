#pragma once

// C ABI for the Rust relay tick lifecycle (engine/relay/src/ffi.rs).
//
// The C++ RelayManager/Lane/Stream classes stay the default path; this
// header is only for callers that link whale_relay built with
// WHALE_RELAY_RUST_BRIDGE=ON, which pulls in the Rust staticlib. Handle
// ownership: manager/stream/entity handles are freed by the matching
// whale_relay_free_* functions and must not be used after freeing.

#include <cstddef>
#include <cstdint>

extern "C" {

void* whale_relay_manager_create();
void whale_relay_free_manager(void* handle);
std::uint32_t whale_relay_lane_count(const void* handle);
bool whale_relay_lane_begin_tick(const void* handle, std::uint32_t lane_id);
bool whale_relay_lane_end_tick(const void* handle, std::uint32_t lane_id, double time, bool force);
bool whale_relay_lane_is_open(const void* handle, std::uint32_t lane_id);
std::uint32_t whale_relay_lane_open_index(const void* handle, std::uint32_t lane_id);
bool whale_relay_lane_fused(const void* handle, std::uint32_t lane_id);
// Test seam mirroring Lane::retire_below_for_test.
void whale_relay_lane_retire_below_for_test(const void* handle, std::uint32_t lane_id, std::uint32_t floor);
std::uint32_t whale_relay_lane_add_consumer(const void* handle, std::uint32_t lane_id, std::uint32_t floor);
bool whale_relay_lane_remove_consumer(const void* handle, std::uint32_t lane_id, std::uint32_t consumer_id);
bool whale_relay_lane_set_consumer_floor(const void* handle, std::uint32_t lane_id, std::uint32_t consumer_id,
                                         std::uint32_t floor);
std::uint32_t whale_relay_lane_oldest_consumer_floor(const void* handle, std::uint32_t lane_id);
std::uint32_t whale_relay_lane_consumer_count(const void* handle, std::uint32_t lane_id);
std::uint32_t whale_relay_lane_stream_count(const void* handle, std::uint32_t lane_id);
bool whale_relay_lane_has_stream(const void* handle, std::uint32_t lane_id, std::uint64_t stream_id);

void* whale_relay_subscribe(const void* handle, std::uint32_t lane_id, std::uint64_t stream_id);
void* whale_relay_reserve(const void* handle, std::uint32_t lane_id, std::uint64_t stream_id);
void whale_relay_free_stream(void* handle);
bool whale_relay_stream_is_valid(const void* handle);
void* whale_relay_stream_create_entity(const void* handle);
void whale_relay_free_entity(void* handle);
bool whale_relay_entity_is_valid(const void* handle);
std::uint32_t whale_relay_entity_slot(const void* handle);
std::uint32_t whale_relay_entity_generation(const void* handle);
bool whale_relay_entity_release(void* handle);
// Consumes the entity handle on success (do not free it afterwards);
// on failure ownership stays with the caller.
bool whale_relay_stream_release_entity(const void* stream, void* entity);

bool whale_relay_stream_set_component(const void* stream, const void* entity, std::uint32_t ty,
                                      const std::uint8_t* payload, std::size_t len);
std::uint32_t whale_relay_stream_oldest_retained(const void* handle);
std::uint32_t whale_relay_stream_newest_retained(const void* handle);
std::uint32_t whale_relay_stream_retained_count(const void* handle);
bool whale_relay_stream_component_at(const void* stream, std::uint32_t index, std::uint32_t slot,
                                     std::uint32_t generation, std::uint32_t ty, std::uint8_t* out,
                                     std::size_t cap, std::size_t* needed);

bool whale_relay_stream_entity_present_at(const void* handle, std::uint32_t index, std::uint32_t slot,
                                          std::uint32_t generation);
bool whale_relay_stream_entity_created_at(const void* handle, std::uint32_t index, std::uint32_t slot,
                                          std::uint32_t generation);
bool whale_relay_stream_entity_released_at(const void* handle, std::uint32_t index, std::uint32_t slot,
                                           std::uint32_t generation);
std::uint32_t whale_relay_stream_entity_version_at(const void* handle, std::uint32_t index,
                                                   std::uint32_t slot, std::uint32_t generation);
std::uint32_t whale_relay_stream_entity_generation_at(const void* handle, std::uint32_t slot);
std::uint32_t whale_relay_stream_entity_capacity(const void* handle);

// Plain-data view of one component delta inside a closed tick.
struct WhaleRelayComponentDeltaView {
    std::uint32_t ty;
    std::uint32_t slot;
    std::uint32_t generation;
    std::uint32_t version;
    std::uint32_t payload_len;
};

bool whale_relay_stream_tick_at(const void* handle, std::uint32_t index, double* out_time,
                                std::uint32_t* out_delta_count);
bool whale_relay_stream_tick_delta(const void* handle, std::uint32_t index, std::uint32_t delta_index,
                                   WhaleRelayComponentDeltaView* view, std::uint8_t* out, std::size_t cap,
                                   std::size_t* needed);

void* whale_relay_consumer_frame_create(const void* handle);
void whale_relay_free_consumer_frame(void* handle);
void whale_relay_consumer_frame_subscribe(void* handle, std::uint32_t lane_id, std::uint64_t stream_id);
void whale_relay_consumer_frame_reserve(void* handle, std::uint32_t lane_id, std::uint64_t stream_id);
void whale_relay_consumer_frame_unsubscribe(void* handle, std::uint32_t lane_id, std::uint64_t stream_id);
void whale_relay_consumer_frame_begin(void* handle);
void whale_relay_consumer_frame_end(void* handle);
bool whale_relay_consumer_frame_pinned(const void* handle, std::uint32_t lane_id, double* out_time,
                                       std::uint32_t* out_index);
bool whale_relay_consumer_frame_target(const void* handle, double* out_time, std::uint32_t* out_index);

// Called once per selected entity by whale_relay_consumer_frame_for_each
// with (slot, generation, version, pinned tick index). Must not throw.
typedef void (*WhaleRelayEntityVisitor)(void* ctx, std::uint32_t slot, std::uint32_t generation,
                                        std::uint32_t version, std::uint32_t tick_index);
// window: 0=Valid, 1=Dirty, 2=Created, 3=Deleted. Returns visited count.
std::uint32_t whale_relay_consumer_frame_for_each(void* handle, std::uint32_t lane_id,
                                                  std::uint64_t stream_id, std::uint8_t window,
                                                  WhaleRelayEntityVisitor visitor, void* ctx);

// Raises the retained-floor marker only (retirement is driven by consumer
// floors at tick close, as in the C++ Stream::set_retained_floor).
void whale_relay_stream_set_retained_floor(const void* handle, std::uint32_t floor);

std::uint32_t whale_relay_invalid_lane();

} // extern "C"
