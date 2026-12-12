add_library(whale_reflection STATIC
    src/FieldAccess.cpp
    src/Reflect.cpp
    src/Registry.cpp
)

target_include_directories(whale_reflection PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(whale_reflection PUBLIC cxx_std_${WHALE_CXX_STANDARD})

# Reflection is deliberately core-only: metadata, stable ids, field access, and
# visitor hooks. It has no scene, RHI, platform, or scripting dependency, so it
# builds and tests with WHALE_BUILD_GRAPHICS=OFF.
target_link_libraries(whale_reflection PUBLIC whale_core)

# Rust bridge slice (see src/ffi.rs): type-name hashing and the static kind/error name tables. The define is PRIVATE on
# whale_reflection because the delegated helpers are header-inline, so every
# consumer must see the same delegation. See engine/scriptvm/CMakeLists.txt
# for the Corrosion pattern this mirrors.
option(WHALE_REFLECTION_RUST_BRIDGE "type-name hashing and the static kind/error name tables through the Rust staticlib bridge" ON)

if(WHALE_REFLECTION_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust reflection bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-reflection
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_reflection PRIVATE whale_reflection_rust-static)
    target_compile_definitions(whale_reflection PRIVATE WHALE_REFLECTION_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_reflection PRIVATE WHALE_REFLECTION_RUST_BRIDGE=0)
endif()


if(MSVC)
    target_compile_options(whale_reflection PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_reflection PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_REFLECTION_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_reflection_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_reflection_rust_smoke PRIVATE whale_reflection)
    add_test(NAME whale_reflection_rust_ffi COMMAND whale_reflection_rust_smoke)
endif()
