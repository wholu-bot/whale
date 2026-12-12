# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust audio crate (src/*.rs, Cargo.toml) is
# bridged in. See the root CMakeLists.txt gate option.
add_library(whale_audio STATIC
    src/AudioBusGraph.cpp
    src/AudioClip.cpp
    src/AudioConvolution.cpp
    src/AudioConvolutionBlend.cpp
    src/AudioConvolutionStereo.cpp
    src/AudioIrStream.cpp
    src/AudioDevice.cpp
    src/AudioDsp.cpp
    src/AudioHrtf.cpp
    src/AudioHrtfIr.cpp
    src/AudioHrirDataset.cpp
    src/AudioHrirBake.cpp
    src/AudioHrirManifest.cpp
    src/AudioMixer.cpp
    src/LoudnessMonitor.cpp
    src/AudioSpatial.cpp
    src/AudioSynth.cpp
    src/AudioSystem.cpp
    src/Cadence.cpp
    src/CadencePlayer.cpp
    src/SoundClass.cpp
    src/StreamSource.cpp
)

target_include_directories(whale_audio PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_audio PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# Audio is graphics-independent: it depends on the ECS for components and on
# miniaudio for the device/decoders only. The mixer never calls ma_engine.
target_link_libraries(whale_audio
    PUBLIC whale_core whale_scene
    PRIVATE whale_miniaudio
)

# Rust bridge slice (see src/ffi.rs): the pure AudioTypes math helpers. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_AUDIO_RUST_BRIDGE "the pure AudioTypes math helpers through the Rust staticlib bridge" ON)

if(WHALE_AUDIO_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust audio bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-audio
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_audio PRIVATE whale_audio_rust-static)
    target_compile_definitions(whale_audio PRIVATE WHALE_AUDIO_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_audio PRIVATE WHALE_AUDIO_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_audio PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_audio PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# Cadence graph runtime (A1). Kept a separate static library so headless tools
# and the tests can link the graph without the device.
add_subdirectory(graph)

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_AUDIO_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_audio_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_audio_rust_smoke PRIVATE whale_audio)
    add_test(NAME whale_audio_rust_ffi COMMAND whale_audio_rust_smoke)
endif()
