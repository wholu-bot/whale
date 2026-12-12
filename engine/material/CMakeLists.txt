# Interim ABI-bridge implementation: restored C++ sources serve as the
# compatibility shim while the Rust material crate (src/*.rs, Cargo.toml) is
# bridged in. See the root CMakeLists.txt gate option.
add_library(whale_material STATIC
    src/ClosureModel.cpp
    src/MaterialCache.cpp
    src/MaterialCompiler.cpp
    src/MaterialDiagnostics.cpp
    src/MaterialEval.cpp
    src/MaterialClosureGraph.cpp
    src/MaterialGraph.cpp
    src/MaterialInstance.cpp
    src/MaterialSerialization.cpp
    src/MaterialParameterCollection.cpp
    src/MaterialPermutation.cpp
)

target_include_directories(whale_material PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(whale_material PUBLIC
    whale_core
)

# Rust bridge slice (see src/ffi.rs): stable material FNV hashing. The define is PUBLIC on
# whale_material because the delegated helpers are header-inline, so every
# consumer must see the same delegation. See engine/scriptvm/CMakeLists.txt
# for the Corrosion pattern this mirrors.
option(WHALE_MATERIAL_RUST_BRIDGE "stable material FNV hashing through the Rust staticlib bridge" ON)

if(WHALE_MATERIAL_RUST_BRIDGE)
    if(APPLE)
        if(CMAKE_OSX_ARCHITECTURES STREQUAL "arm64")
            set(Rust_CARGO_TARGET aarch64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES STREQUAL "x86_64")
            set(Rust_CARGO_TARGET x86_64-apple-darwin CACHE STRING "Rust target triple" FORCE)
        elseif(CMAKE_OSX_ARCHITECTURES MATCHES ";")
            message(FATAL_ERROR
                "The Rust material bridge must be configured for one macOS architecture at a time. "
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
        CRATES whale-material
        CRATE_TYPES staticlib
        FLAGS --locked
    )
    target_link_libraries(whale_material PRIVATE whale_material_rust-static)
    target_compile_definitions(whale_material PUBLIC WHALE_MATERIAL_RUST_BRIDGE=1)
else()
    target_compile_definitions(whale_material PUBLIC WHALE_MATERIAL_RUST_BRIDGE=0)
endif()


if(MSVC)
    target_compile_options(whale_material PRIVATE /W4 /permissive- /Zc:__cplusplus /utf-8)
else()
    target_compile_options(whale_material PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

# FFI smoke test for the bridge slice. Built only with the bridge so the
# OFF build stays Rust-free.
if(WHALE_MATERIAL_RUST_BRIDGE)
    enable_testing()
    add_executable(whale_material_rust_smoke
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/ffi_smoke.cpp
    )
    target_link_libraries(whale_material_rust_smoke PRIVATE whale_material)
    add_test(NAME whale_material_rust_ffi COMMAND whale_material_rust_smoke)
endif()
