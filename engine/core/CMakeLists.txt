add_library(whale_core STATIC
    src/AppPaths.cpp
    src/Assert.cpp
    src/AtomicFile.cpp
    src/BoundedProcess.cpp
    src/Log.cpp
    src/ShadowCascade.cpp
    src/Subsystem.cpp
    src/UploadScheduler.cpp
    # Interim ABI-bridge implementations for terrain streaming; the Rust
    # terrain crate (src/lib.rs in this directory) is bridged in behind them.
    src/AsyncPageSaver.cpp
    src/PageProvider.cpp
    src/PageStreamer.cpp
    src/PagedHeightfield.cpp
    # Consolidated utility clusters (formerly standalone modules):
    # math ops, containers, sync primitives, sampling sequences,
    # and ordered containers now live in whale_core by design.
    src/Vec.cpp
    src/AABB.cpp
    src/Array.cpp
    src/DeterministicRng.cpp
    src/HashMap.cpp
    src/JsonText.cpp
    src/Mat4.cpp
    src/Math.cpp
    src/Memory.cpp
    src/Quat.cpp
    src/Time.cpp
    src/Transform.cpp
)

target_include_directories(whale_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_core PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# PUBLIC so every consumer sees the same capability truth table as whale_core.
target_compile_definitions(whale_core PUBLIC
    WHALE_ENABLE_MOBILE_RENDERER=$<BOOL:${WHALE_ENABLE_MOBILE_RENDERER}>
    WHALE_ENABLE_VR_STEREO=$<BOOL:${WHALE_ENABLE_VR_STEREO}>
)

# Rust bridge slice (see src/ffi.rs): the terrain page-key hash. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_CORE_RUST_BRIDGE "the terrain page-key hash through the Rust staticlib bridge" ON)

if(WHALE_CORE_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust core bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-terrain
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_core PRIVATE whale_core_rust-static)
    target_compile_definitions(whale_core PUBLIC WHALE_CORE_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_core PUBLIC WHALE_CORE_RUST_BRIDGE=0)
endif()


if(MSVC)
    target_compile_options(whale_core PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(UNIX AND NOT APPLE)
    target_link_libraries(whale_core PUBLIC pthread)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_CORE_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_core_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_core_rust_smoke PRIVATE whale_core)
    add_test(NAME whale_core_rust_ffi COMMAND whale_core_rust_smoke)
endif()
