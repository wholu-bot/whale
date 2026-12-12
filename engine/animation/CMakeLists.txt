add_library(whale_animation STATIC
    src/Blend.cpp
    src/Blend2D.cpp
    src/ControlRig.cpp
    src/Events.cpp
    src/FootGround.cpp
    src/FootPlacement.cpp
    src/Graph.cpp
    src/Ik.cpp
    src/Montage.cpp
    src/MotionBuild.cpp
    src/MotionDatabase.cpp
    src/MotionMatcher.cpp
    src/MotionQuery.cpp
    src/Player.cpp
    src/Pose.cpp
    src/Retarget.cpp
    src/Sampler.cpp
    src/Skeleton.cpp
    src/StateMachine.cpp
    src/Sync.cpp
    # Stopgap: the C++ ABI for validate_morph_set until the Rust bridge exports
    # it. Delete this line when it does -- see the note at the bottom of the file.
    src/MorphBridge.cpp
    # Stopgap: the C++ ABI for the morph-affected material fallback state
    # machine until the Rust bridge exports it. Delete this line when it
    # does -- see the note at the bottom of the file.
    src/MorphFallbackBridge.cpp
    # Stopgap: the C++ ABI for the morph core evaluation functions until the
    # Rust bridge exports them. Delete this line when it does -- see the note
    # at the bottom of the file.
    src/MorphCoreBridge.cpp
)

target_include_directories(whale_animation PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_animation PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# Animation is deliberately graphics-independent: it owns skeletons, poses,
# clips, sampling, blending, state machines, and IK math only.
target_link_libraries(whale_animation PUBLIC whale_core)

# Rust bridge slice (see src/ffi.rs): clip-time wrapping, retarget time, name hashing and motion tags. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_ANIMATION_RUST_BRIDGE "clip-time wrapping, retarget time, name hashing and motion tags through the Rust staticlib bridge" ON)

if(WHALE_ANIMATION_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust animation bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-animation
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_animation PRIVATE whale_animation_rust-static)
    target_compile_definitions(whale_animation PRIVATE WHALE_ANIMATION_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_animation PRIVATE WHALE_ANIMATION_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_animation PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_animation PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_ANIMATION_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_animation_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_animation_rust_smoke PRIVATE whale_animation)
    add_test(NAME whale_animation_rust_ffi COMMAND whale_animation_rust_smoke)
endif()

