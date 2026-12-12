# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust particles crate (src/*.rs, Cargo.toml) is
# bridged in. See the root CMakeLists.txt gate option.
add_library(whale_particles STATIC
    src/EmitterAsset.cpp
    src/ParticleBudget.cpp
    src/ParticleComponents.cpp
    src/ParticleCurve.cpp
    src/ParticleRender.cpp
    src/ParticleRng.cpp
    src/ParticleSceneSystem.cpp
    src/ParticleSystem.cpp
    src/ParticlePlaybackType.cpp
)

target_include_directories(whale_particles PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(whale_particles PUBLIC
    whale_core
    whale_scene
)

# Rust bridge slice (see src/ffi.rs): the scalar PCG32 generator methods. The define is PUBLIC on
# whale_particles because the delegated helpers are header-inline, so every
# consumer must see the same delegation. See engine/scriptvm/CMakeLists.txt
# for the Corrosion pattern this mirrors.
option(WHALE_PARTICLES_RUST_BRIDGE "the scalar PCG32 generator methods through the Rust staticlib bridge" ON)

if(WHALE_PARTICLES_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust particles bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-particles
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_particles PRIVATE whale_particles_rust-static)
    target_compile_definitions(whale_particles PUBLIC WHALE_PARTICLES_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_particles PUBLIC WHALE_PARTICLES_RUST_BRIDGE=0)
endif()


if(MSVC)
    target_compile_options(whale_particles PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_particles PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_PARTICLES_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_particles_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_particles_rust_smoke PRIVATE whale_particles)
    add_test(NAME whale_particles_rust_ffi COMMAND whale_particles_rust_smoke)
endif()
