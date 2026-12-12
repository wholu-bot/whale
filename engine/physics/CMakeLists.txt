add_library(whale_physics STATIC
    src/Character.cpp
    src/DebugRenderer.cpp
    src/DestructionSystem.cpp
    src/FractureAsset.cpp
    src/FractureGenerator.cpp
    src/Joints.cpp
    src/Layers.cpp
    src/PhysicsWorld.cpp
    src/Queries.cpp
    src/ShapeFactory.cpp
    src/Vehicle.cpp
)

target_include_directories(whale_physics PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_physics PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# Jolt is part of the public interface because DebugRenderer.h exposes the
# JPH_DEBUG_RENDERER switch, and the compile definitions must stay consistent.
target_link_libraries(whale_physics PUBLIC whale_core Jolt::Jolt)

# Rust bridge slice (see src/ffi.rs): shape cache keys and analytic volumes. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_PHYSICS_RUST_BRIDGE "shape cache keys and analytic volumes through the Rust staticlib bridge" ON)

if(WHALE_PHYSICS_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust physics bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-physics
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_physics PRIVATE whale_physics_rust-static)
    target_compile_definitions(whale_physics PRIVATE WHALE_PHYSICS_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_physics PRIVATE WHALE_PHYSICS_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_physics PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_physics PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_PHYSICS_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_physics_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_physics_rust_smoke PRIVATE whale_physics)
    add_test(NAME whale_physics_rust_ffi COMMAND whale_physics_rust_smoke)
endif()
