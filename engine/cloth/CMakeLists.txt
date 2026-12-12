# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust cloth crate (src/*.rs, Cargo.toml) is
# bridged in. See the root CMakeLists.txt gate option.
add_library(whale_cloth STATIC
    src/Cloth.cpp
    src/ClothCharacter.cpp
)

target_include_directories(whale_cloth PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_cloth PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# Cloth is CPU-only and graphics-independent. It consumes skeleton palettes as
# plain Mat4 values, so it does not link the animation module.
target_link_libraries(whale_cloth PUBLIC whale_core)

# Rust bridge slice (see src/ffi.rs): procedural cape generation. See
# engine/scriptvm/CMakeLists.txt for the Corrosion pattern this mirrors.
option(WHALE_CLOTH_RUST_BRIDGE "procedural cape generation through the Rust staticlib bridge" ON)

if(WHALE_CLOTH_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust cloth bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-cloth
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_cloth PRIVATE whale_cloth_rust-static)
    target_compile_definitions(whale_cloth PRIVATE WHALE_CLOTH_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_cloth PRIVATE WHALE_CLOTH_RUST_BRIDGE=0)
endif()

if(MSVC)
    target_compile_options(whale_cloth PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_cloth PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_CLOTH_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_cloth_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_cloth_rust_smoke PRIVATE whale_cloth)
    add_test(NAME whale_cloth_rust_ffi COMMAND whale_cloth_rust_smoke)
endif()
