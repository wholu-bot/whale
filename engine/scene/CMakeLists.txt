# Interim ABI-bridge implementation: the C++ sources below are restored from
# the pre-port tree so group-3 consumers keep linking while the Rust scene
# crate (src/*.rs, Cargo.toml) is bridged in module by module. The Rust crate
# is the replacement implementation; this target is its compatibility shim
# until the FFI bridge lands (see docs completion index in the working tree).
add_library(whale_scene STATIC
    src/ComponentRegistry.cpp
    src/Hierarchy.cpp
    src/Hlod.cpp
    src/Scene.cpp
    src/SceneSerialization.cpp
    src/PvsSolver.cpp
    src/Serialization.cpp
    src/SimulationLoop.cpp
    src/Systems.cpp
    src/SystemScheduler.cpp
    src/TransformSystem.cpp
    src/systems/AnimationSystem.cpp
    src/systems/BehaviorTreeSystem.cpp
    src/systems/DestructionSyncSystem.cpp
    src/systems/NavigationSystem.cpp
    src/systems/PhysicsSyncSystem.cpp
    # Mosaic partition, HLOD handoff, streaming sources and the authored world
    # asset. The Rust scene crate is the eventual home; these stay until its FFI
    # bridge exposes the same C++ ABI.
)

target_include_directories(whale_scene PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_scene PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# Scene is deliberately independent of the graphics stack: it links core,
# animation, navigation, ai, and physics. The dependency direction is
# scene -> ai -> navigation -> core, so Recast/Detour never leak into ECS
# headers and the behavior tree runtime never sees scene types.
target_link_libraries(whale_scene PUBLIC whale_core whale_animation whale_navigation whale_ai whale_physics)

# Rust bridge slice (see src/ffi.rs): scene-JSON discrimination and entity counting. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_SCENE_RUST_BRIDGE "scene-JSON discrimination and entity counting through the Rust staticlib bridge" ON)

if(WHALE_SCENE_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust scene bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-scene
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_scene PRIVATE whale_scene_rust-static)
    target_compile_definitions(whale_scene PRIVATE WHALE_SCENE_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_scene PRIVATE WHALE_SCENE_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_scene PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_scene PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_SCENE_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_scene_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_scene_rust_smoke PRIVATE whale_scene)
    add_test(NAME whale_scene_rust_ffi COMMAND whale_scene_rust_smoke)
endif()

