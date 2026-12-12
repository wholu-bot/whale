# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust ecs crate (src/*.rs, Cargo.toml) is
# bridged in. See the root CMakeLists.txt gate option.
# ECS: archetype chunk storage, command buffers, observers and processing
# phases for high-count simulation. Graphics- and world-free: depends only on
# core, so the headless CI lane exercises the same storage the systems run over.
add_library(whale_ecs STATIC
    src/Ecs.cpp
    src/CommandBuffer.cpp
    src/Observers.cpp
    src/Phases.cpp
    src/Query.cpp
    src/Scheduler.cpp
    src/ConcurrentStore.cpp
)

target_include_directories(whale_ecs PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_ecs PUBLIC cxx_std_${WHALE_CXX_STANDARD})

target_link_libraries(whale_ecs
    PUBLIC whale_core
)

# Rust bridge slice (see src/ffi.rs): entity-handle validity and packing. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_ECS_RUST_BRIDGE "entity-handle validity and packing through the Rust staticlib bridge" ON)

if(WHALE_ECS_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust ecs bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-ecs
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_ecs PRIVATE whale_ecs_rust-static)
    target_compile_definitions(whale_ecs PUBLIC WHALE_ECS_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_ecs PUBLIC WHALE_ECS_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_ecs PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_ecs PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_ECS_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_ecs_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_ecs_rust_smoke PRIVATE whale_ecs)
    add_test(NAME whale_ecs_rust_ffi COMMAND whale_ecs_rust_smoke)
endif()
