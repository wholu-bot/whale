# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust relay crate (src/*.rs, Cargo.toml) is
# bridged in. First bridged slice: the tick lifecycle C ABI in
# include/whale/relay/RelayFfi.h (manager/lane/stream/entity handles over
# the Rust port; the C++ classes stay the default path and the shared
# slot_reuse counters are deliberately not bridged — see src/ffi.rs).
# See engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_RELAY_RUST_BRIDGE "expose the Rust relay tick lifecycle through the C ABI bridge" ON)
# Relay: deferred producer -> consumer state handoff. Lanes, streams, closed
# tick snapshots, move-only refcounted handles, consumer windows, reclaim and
# the retained-tick fuse. Graphics- and ECS-independent: depends only on
# whale_core, so the headless CI lane covers it.
add_library(whale_relay STATIC
    src/Relay.cpp
)

target_include_directories(whale_relay PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_relay PUBLIC cxx_std_${WHALE_CXX_STANDARD})

target_link_libraries(whale_relay
    PUBLIC whale_core
)

if(WHALE_RELAY_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust relay bridge must be configured for one macOS architecture at a time. "
                "Configure arm64 and x86_64 builds separately.")
        endif()
    endif()

    include(FetchContent)
    FetchContent_Declare(
        Corrosion
        GIT_REPOSITORY https://github.com/corrosion-rs/corrosion.git
        GIT_TAG v0.5.2
        GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(Corrosion)

    corrosion_import_crate(
        MANIFEST_PATH "${PROJECT_SOURCE_DIR}/Cargo.toml"
        CRATES whale-relay
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_relay PRIVATE whale_relay_rust-static)
    target_compile_definitions(whale_relay PRIVATE WHALE_RELAY_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_relay PRIVATE WHALE_RELAY_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_relay PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_relay PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the lifecycle bridge: exercises manager/lane/stream/
# entity handles and one closed tick end to end through the C ABI. Built
# only with the bridge so the OFF build stays Rust-free.
if(WHALE_RELAY_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_relay_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_relay_rust_smoke PRIVATE whale_relay)
    add_test(NAME whale_relay_rust_ffi COMMAND whale_relay_rust_smoke)
endif()
